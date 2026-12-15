import os
import pathlib
import time

import cv2
import numpy as np

d = pathlib.Path.cwd()
cap = cv2.VideoCapture(
    "http://develop.home.arpa:18086/api/stream.mp4",
    cv2.CAP_FFMPEG,
    [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 6000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 4000],
)
t = 0
cx = 382
cy = 303
seen = 0
with (d / "track.csv").open("a", buffering=1) as f:
    while cap.isOpened() and not (d / "end").exists():
        ok, frame = cap.read()
        if not ok:
            break
        now = time.monotonic()
        if now - t < 0.06:
            continue
        t = now
        im = cv2.resize(frame, (960, 540), interpolation=cv2.INTER_AREA)
        b, g, r = cv2.split(im)
        y, x = np.nonzero((r > 190) & (r.astype("int16") - g > 58) & (r.astype("int16") - b > 55))
        if now - seen > 1.5:
            good = (x > 260) & (x < 800) & (y > 140) & (y < 490)
        else:
            good = (abs(x - cx) < 110) & (abs(y - cy) < 80)
        x = x[good]
        y = y[good]
        if len(x) > 40:
            seen = now
            cx, cy = map(float, (np.median(x), np.median(y)))
            print(time.time(), cx, cy, len(x), sep=",", file=f)
        cv2.imwrite(str(d / "cam-next.jpg"), im)
        os.replace(d / "cam-next.jpg", d / "cam.jpg")
