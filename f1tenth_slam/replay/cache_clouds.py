import sys, numpy as np
from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory
r = make_reader(open(sys.argv[1], "rb"), decoder_factories=[DecoderFactory()])
dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("b", "u1"), ("g", "u1"), ("r", "u1"), ("a", "u1")])
ts, P, C, idx = [], [], [], [0]
rng = np.random.default_rng(0)
for _, ch, m, x in r.iter_decoded_messages(topics=["zed/points"]):
    a = np.frombuffer(x.data, dt)
    keep = rng.random(len(a)) < 0.35
    a = a[keep]
    ts.append(x.timestamp.seconds * 10**9 + x.timestamp.nanos)
    P.append(np.stack([a["x"], a["y"], a["z"]], 1)); C.append(np.stack([a["r"], a["g"], a["b"]], 1))
    idx.append(idx[-1] + len(a))
np.savez(sys.argv[2], t=np.array(ts, np.int64), p=np.concatenate(P), c=np.concatenate(C), idx=np.array(idx))
print("clouds", len(ts), "points", idx[-1])
