"""Copy a replay MCAP and add the offline-cleaned SLAM result (from fuse.py) on the replay clock.
   python merge_clean.py <replay.mcap> <clean_run_dir> <out.mcap>
Adds: slam_clean/map (dense colored map, foxglove.PointCloud in frame clean_map),
      slam_clean/path (foxglove.PosesInFrame), tf clean_map -> clean_camera for every frame.
The replay MCAP's replay/info message gives the offset from recorded to replay time."""
import sys
import numpy as np
try:
    import open3d as o3d
except ImportError:   # only main() needs it
    o3d = None
from google.protobuf.descriptor_pb2 import FileDescriptorSet
from mcap.reader import make_reader
from mcap.writer import Writer
from mcap_protobuf.decoder import DecoderFactory
from foxglove_schemas_protobuf.FrameTransform_pb2 import FrameTransform
from foxglove_schemas_protobuf.PackedElementField_pb2 import PackedElementField
from foxglove_schemas_protobuf.PointCloud_pb2 import PointCloud
from foxglove_schemas_protobuf.PosesInFrame_pb2 import PosesInFrame


def fd_set(msg_cls):
    """FileDescriptorSet for a generated message type and its dependencies."""
    fds, seen, todo = FileDescriptorSet(), set(), [msg_cls.DESCRIPTOR.file]
    while todo:
        f = todo.pop()
        if f.name in seen:
            continue
        seen.add(f.name)
        f.CopyToProto(fds.file.add())
        todo.extend(f.dependencies)
    return fds.SerializeToString()


def stamp(msg, ns):
    msg.timestamp.seconds, msg.timestamp.nanos = int(ns // 10**9), int(ns % 10**9)


def main():
    src, run, dst = sys.argv[1:4]
    traj = np.loadtxt(f"{run}/trajectory_map.csv", delimiter=",", skiprows=1)
    cloud = o3d.io.read_point_cloud(f"{run}/dense_map.ply").voxel_down_sample(0.03)
    P = np.asarray(cloud.points, np.float32)
    C = (np.clip(np.asarray(cloud.colors), 0, 1) * 255).astype(np.uint8)

    with open(src, "rb") as fin, open(dst, "wb") as fout:
        reader = make_reader(fin)
        offset = None
        with open(src, "rb") as f:   # replay/info holds the recorded -> replay time offset
            for _, _, _, msg in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages(topics=["replay/info"]):
                offset = msg.time_offset_ns
                break
        if offset is None:
            raise SystemExit("no replay/info in " + src)

        writer = Writer(fout)
        writer.start()
        schema_ids, channel_ids = {}, {}
        n = 0
        for schema, ch, m in reader.iter_messages(log_time_order=True):
            if schema is not None and schema.id not in schema_ids:
                schema_ids[schema.id] = writer.register_schema(schema.name, schema.encoding, schema.data)
            if ch.id not in channel_ids:
                channel_ids[ch.id] = writer.register_channel(ch.topic, ch.message_encoding,
                                                             schema_ids.get(ch.schema_id, 0), ch.metadata)
            writer.add_message(channel_ids[ch.id], m.log_time, m.data, m.publish_time, m.sequence)
            n += 1

        pc_schema = writer.register_schema("foxglove.PointCloud", "protobuf", fd_set(PointCloud))
        pose_schema = writer.register_schema("foxglove.PosesInFrame", "protobuf", fd_set(PosesInFrame))
        tf_schema = writer.register_schema("foxglove.FrameTransform", "protobuf", fd_set(FrameTransform))
        pc_ch = writer.register_channel("slam_clean/map", "protobuf", pc_schema)
        path_ch = writer.register_channel("slam_clean/path", "protobuf", pose_schema)
        tf_ch = writer.register_channel("slam_clean/tf", "protobuf", tf_schema)

        t0 = int(traj[0, 0]) + offset
        pc = PointCloud(frame_id="clean_map", point_stride=16)
        stamp(pc, t0)
        pc.pose.orientation.w = 1.0
        for name, off, typ in (("x", 0, PackedElementField.FLOAT32), ("y", 4, PackedElementField.FLOAT32),
                               ("z", 8, PackedElementField.FLOAT32), ("red", 12, PackedElementField.UINT8),
                               ("green", 13, PackedElementField.UINT8), ("blue", 14, PackedElementField.UINT8),
                               ("alpha", 15, PackedElementField.UINT8)):
            pc.fields.add(name=name, offset=off, type=typ)
        buf = np.zeros(len(P), dtype=[("p", "<f4", 3), ("c", "u1", 3), ("a", "u1")])
        buf["p"], buf["c"], buf["a"] = P, C, 255
        pc.data = buf.tobytes()
        path = PosesInFrame(frame_id="clean_map")
        stamp(path, t0)
        for r in traj[::5]:
            pose = path.poses.add()
            pose.position.x, pose.position.y, pose.position.z = r[1:4]
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = r[4:8]
        # the map and path are static: repeat them every 2 s so Foxglove shows them from anywhere in the timeline
        t_end = int(traj[-1, 0]) + offset
        for t in range(t0, t_end + 1, 2 * 10**9):
            stamp(pc, t); stamp(path, t)
            writer.add_message(pc_ch, t, pc.SerializeToString(), t)
            writer.add_message(path_ch, t, path.SerializeToString(), t)
        for r in traj:
            t = int(r[0]) + offset
            tf = FrameTransform(parent_frame_id="clean_map", child_frame_id="clean_camera")
            stamp(tf, t)
            tf.translation.x, tf.translation.y, tf.translation.z = r[1:4]
            tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w = r[4:8]
            writer.add_message(tf_ch, t, tf.SerializeToString(), t)
        writer.finish()
    print(f"copied {n} messages, added clean map ({len(P)} points), path and {len(traj)} poses -> {dst}")


if __name__ == "__main__":
    main()
