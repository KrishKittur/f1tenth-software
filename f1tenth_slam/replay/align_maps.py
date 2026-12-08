"""Keep every ORB-SLAM3 map visible after tracking losses by anchoring each one to the ZED SDK odometry.
   python align_maps.py <replay.mcap> <out.mcap>
ORB-SLAM3 starts a new map (with its own origin) after a loss and slam/map only shows the current one.
The ZED SDK tracking (tf map -> zed_camera) keeps running through the loss, so each SLAM map k gets
    T_map_slammap_k = T_map_zedcam(t) * T_zedcam_leftoptical * inv(T_slammap_slamcam(t))
taken where map k joins its neighbour (map 0: its last tracked poses, later maps: their first ones).
Adds: tf map -> slam_map (alignment of the current map, so slam/map and slam_camera show in "map"),
      slam_all/map (foxglove.PointCloud in "map": all maps so far, old ones frozen)."""
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R
from mcap.reader import make_reader
from mcap.writer import Writer
from mcap_protobuf.decoder import DecoderFactory
from foxglove_schemas_protobuf.FrameTransform_pb2 import FrameTransform
from foxglove_schemas_protobuf.PackedElementField_pb2 import PackedElementField
from foxglove_schemas_protobuf.PointCloud_pb2 import PointCloud
from merge_clean import fd_set, stamp


def mat(tf):
    T = np.eye(4)
    q = tf.rotation
    T[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = tf.translation.x, tf.translation.y, tf.translation.z
    return T


def ns(ts):
    return ts.seconds * 10**9 + ts.nanos


def main():
    src, dst = sys.argv[1:3]
    zed, slam, status, clouds, T_zo = [], [], [], [], None
    with open(src, "rb") as f:
        for _, ch, m, msg in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages(
                topics=["tf", "slam/status", "slam/map"], log_time_order=True):
            if ch.topic == "tf":
                pair = (msg.parent_frame_id, msg.child_frame_id)
                if pair == ("map", "zed_camera"):
                    zed.append((ns(msg.timestamp), mat(msg)))
                elif pair == ("slam_map", "slam_camera"):
                    slam.append((m.log_time, ns(msg.timestamp), mat(msg)))
                elif pair == ("zed_camera", "zed_left_optical"):
                    T_zo = mat(msg)
            elif ch.topic == "slam/status":
                status.append((m.log_time, msg.maps))
            else:
                pts = np.frombuffer(msg.data, np.float32).reshape(-1, msg.point_stride // 4)[:, :3]
                clouds.append((m.log_time, pts))
    if not zed or not slam or T_zo is None:
        raise SystemExit("need tf map->zed_camera, slam_map->slam_camera and zed_camera->zed_left_optical")

    st_t = np.array([s[0] for s in status])
    st_maps = np.array([s[1] for s in status])
    seg = lambda t: int(st_maps[max(0, np.searchsorted(st_t, t, "right") - 1)]) - 1
    zed_t = np.array([z[0] for z in zed])

    # per map: alignment samples where both trackers have a pose
    samples = {}
    for log_t, t, T_sc in slam:
        i = int(np.argmin(np.abs(zed_t - t)))
        if abs(zed_t[i] - t) < 40e6:
            samples.setdefault(seg(log_t), []).append(zed[i][1] @ T_zo @ np.linalg.inv(T_sc))
    align = {}
    for k, A in samples.items():
        A = A[-5:] if k == 0 else A[:5]
        T = np.eye(4)
        T[:3, :3] = R.from_matrix([a[:3, :3] for a in A]).mean().as_matrix()
        T[:3, 3] = np.mean([a[:3, 3] for a in A], axis=0)
        align[k] = T
    print("maps aligned:", {k: np.round(v[:3, 3], 2).tolist() for k, v in align.items()})

    with open(src, "rb") as fin, open(dst, "wb") as fout:
        w = Writer(fout)
        w.start()
        S, C = {}, {}
        for sch, ch, m in make_reader(fin).iter_messages(log_time_order=True):
            if sch is not None and sch.id not in S:
                S[sch.id] = w.register_schema(sch.name, sch.encoding, sch.data)
            if ch.id not in C:
                C[ch.id] = w.register_channel(ch.topic, ch.message_encoding, S.get(ch.schema_id, 0), ch.metadata)
            w.add_message(C[ch.id], m.log_time, m.data, m.publish_time, m.sequence)

        tf_ch = w.register_channel("slam_all/tf", "protobuf",
                                   w.register_schema("foxglove.FrameTransform", "protobuf", fd_set(FrameTransform)))
        pc_ch = w.register_channel("slam_all/map", "protobuf",
                                   w.register_schema("foxglove.PointCloud", "protobuf", fd_set(PointCloud)))
        # whole file at 20 Hz plus every SLAM update, so slam_map is always connected to map
        summary = make_reader(open(src, "rb")).get_summary().statistics
        ticks = range(summary.message_start_time, summary.message_end_time + 1, 50_000_000)
        first = min(align)
        for t in sorted(set(ticks) | {s[0] for s in status} | {s[0] for s in slam}):
            k = seg(t) if t >= st_t[0] else first
            A = align.get(k, align[first])
            tf = FrameTransform(parent_frame_id="map", child_frame_id="slam_map")
            stamp(tf, t)
            tf.translation.x, tf.translation.y, tf.translation.z = A[:3, 3]
            q = R.from_matrix(A[:3, :3]).as_quat()
            tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w = q
            w.add_message(tf_ch, t, tf.SerializeToString(), t)

        frozen = {}   # last cloud of each map, in "map"
        for t, pts in clouds:
            k = seg(t)
            if k in align:
                frozen[k] = pts @ align[k][:3, :3].T + align[k][:3, 3]
            allp = np.vstack(list(frozen.values())).astype(np.float32) if frozen else np.zeros((0, 3), np.float32)
            pc = PointCloud(frame_id="map", point_stride=12)
            stamp(pc, t)
            pc.pose.orientation.w = 1.0
            for name, off in (("x", 0), ("y", 4), ("z", 8)):
                pc.fields.add(name=name, offset=off, type=PackedElementField.FLOAT32)
            pc.data = allp.tobytes()
            w.add_message(pc_ch, t, pc.SerializeToString(), t)
        w.finish()
    print(f"{len(align)} maps, {len(clouds)} clouds -> {dst}")


if __name__ == "__main__":
    main()
