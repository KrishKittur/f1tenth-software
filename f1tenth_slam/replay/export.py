import sys, os, numpy as np
from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory
src, ds = sys.argv[1], sys.argv[2]
r = make_reader(open(src, "rb"), decoder_factories=[DecoderFactory()])
imgs = {}; imu = open(ds + "/imu.csv", "w"); vesc = open(ds + "/vesc.csv", "w"); n = 0
for _, ch, m, x in r.iter_decoded_messages(topics=["zed/left/image", "zed/right/image", "zed/imu", "vesc/state"]):
    if ch.topic == "zed/imu":
        g, a = x.angular_velocity_rads, x.linear_acceleration_ms2
        imu.write(f"{x.timestamp_ns},{g.x},{g.y},{g.z},{a.x},{a.y},{a.z}\n")
    elif ch.topic == "vesc/state":
        vesc.write(f"{m.log_time},{x.speed_mps},{x.tachometer},{x.erpm}\n")
    else:
        t = x.timestamp.seconds * 10**9 + x.timestamp.nanos
        side = "left" if "left" in ch.topic else "right"
        open(f"{ds}/{side}/{t}.jpg", "wb").write(x.data)
        imgs.setdefault(t, set()).add(side)
with open(ds + "/frames.csv", "w") as f:
    for t in sorted(imgs):
        if imgs[t] == {"left", "right"}:
            f.write(f"{t},left/{t}.jpg,right/{t}.jpg\n"); n += 1
print("frames", n)
