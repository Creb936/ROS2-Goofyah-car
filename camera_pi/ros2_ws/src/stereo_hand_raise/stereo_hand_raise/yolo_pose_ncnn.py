"""YOLO pose (Ultralytics NCNN export) on the CPU with the ncnn Python bindings.

The Ultralytics NCNN export of a pose model has one input "in0" (RGB, 0..1, the export
size) and one output "out0" of shape (56, N): per anchor cx cy w h, person score and
17 keypoints x y confidence (all in input pixels, scores already through a sigmoid).
"""
import cv2
import ncnn
import numpy as np

# COCO keypoint indices
NOSE = 0
L_SHOULDER, R_SHOULDER = 5, 6
L_ELBOW, R_ELBOW = 7, 8
L_WRIST, R_WRIST = 9, 10
L_HIP, R_HIP = 11, 12

SKELETON = [(5, 7), (7, 9), (6, 8), (8, 10), (5, 6), (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16), (0, 1), (0, 2), (1, 3), (2, 4)]


class YoloPoseNcnn:
    def __init__(self, param_path, bin_path, input_hw=(480, 640), threads=4):
        self.input_h, self.input_w = input_hw
        self.net = ncnn.Net()
        self.net.opt.use_vulkan_compute = False
        self.net.opt.num_threads = threads
        if self.net.load_param(param_path) != 0 or self.net.load_model(bin_path) != 0:
            raise RuntimeError(f'cannot load NCNN model {param_path} / {bin_path}')

    def letterbox(self, bgr):
        """Resize keeping the aspect ratio and pad to the export size (Ultralytics style)."""
        h, w = bgr.shape[:2]
        scale = min(self.input_w / w, self.input_h / h)
        nw, nh = round(w * scale), round(h * scale)
        pad_x, pad_y = (self.input_w - nw) / 2, (self.input_h - nh) / 2
        img = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR) if (nw, nh) != (w, h) else bgr
        top, left = round(pad_y - 0.1), round(pad_x - 0.1)
        img = cv2.copyMakeBorder(img, top, self.input_h - nh - top, left, self.input_w - nw - left,
                                 cv2.BORDER_CONSTANT, value=(114, 114, 114))
        return img, scale, left, top

    def detect(self, bgr, conf=0.4, iou=0.5):
        """Return a list of (score, [x1, y1, x2, y2], keypoints (17, 3)) in image pixels."""
        img, scale, left, top = self.letterbox(bgr)
        mat = ncnn.Mat.from_pixels(img, ncnn.Mat.PixelType.PIXEL_BGR2RGB, self.input_w, self.input_h)
        mat.substract_mean_normalize([], [1 / 255.0] * 3)
        ex = self.net.create_extractor()
        ex.input('in0', mat)
        _, out = ex.extract('out0')
        pred = np.array(out)                       # (56, N)
        scores = pred[4]
        keep = scores > conf
        if not keep.any():
            return []
        pred = pred[:, keep].T                     # (M, 56)
        cx, cy, bw, bh = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
        boxes_xywh = np.stack([cx - bw / 2, cy - bh / 2, bw, bh], axis=1)
        idx = cv2.dnn.NMSBoxes(boxes_xywh.tolist(), pred[:, 4].tolist(), conf, iou)
        results = []
        for i in np.array(idx).reshape(-1):
            x, y, w, h = boxes_xywh[i]
            box = np.array([x, y, x + w, y + h])
            kpts = pred[i, 5:].reshape(17, 3).copy()
            # back from the letterboxed input to the camera image
            box[[0, 2]] = (box[[0, 2]] - left) / scale
            box[[1, 3]] = (box[[1, 3]] - top) / scale
            kpts[:, 0] = (kpts[:, 0] - left) / scale
            kpts[:, 1] = (kpts[:, 1] - top) / scale
            results.append((float(pred[i, 4]), box, kpts))
        return results


def hand_raised(kpts, kpt_conf=0.5, margin=0.3):
    """True when a wrist is above its shoulder by more than margin * body scale.

    Body scale is the torso length (shoulder to hip) or, without visible hips, twice the
    shoulder width, so the rule works at any distance from the camera.
    """
    ok = kpts[:, 2] > kpt_conf
    if not (ok[L_SHOULDER] or ok[R_SHOULDER]):
        return False
    scale = None
    if ok[L_SHOULDER] and ok[R_SHOULDER]:
        sh_mid = (kpts[L_SHOULDER, :2] + kpts[R_SHOULDER, :2]) / 2
        if ok[L_HIP] and ok[R_HIP]:
            scale = np.linalg.norm((kpts[L_HIP, :2] + kpts[R_HIP, :2]) / 2 - sh_mid)
        else:
            scale = 2 * np.linalg.norm(kpts[L_SHOULDER, :2] - kpts[R_SHOULDER, :2])
    for shoulder, wrist in ((L_SHOULDER, L_WRIST), (R_SHOULDER, R_WRIST)):
        if not (ok[shoulder] and ok[wrist]):
            continue
        s = scale if scale else abs(kpts[wrist, 1] - kpts[shoulder, 1])
        if kpts[wrist, 1] < kpts[shoulder, 1] - margin * s:
            return True
    return False


def draw_person(img, box, kpts, raised, kpt_conf=0.5, label=None):
    color = (0, 0, 255) if raised else (0, 200, 0)
    x1, y1, x2, y2 = (int(v) for v in box)
    cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
    for a, b in SKELETON:
        if kpts[a, 2] > kpt_conf and kpts[b, 2] > kpt_conf:
            cv2.line(img, (int(kpts[a, 0]), int(kpts[a, 1])), (int(kpts[b, 0]), int(kpts[b, 1])), color, 2)
    for x, y, c in kpts:
        if c > kpt_conf:
            cv2.circle(img, (int(x), int(y)), 3, (255, 255, 255), -1)
    text = label or ('HAND RAISED' if raised else 'person')
    cv2.putText(img, text, (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
