"""YOLO 的前處理、後處理（純 Python＋numpy，電腦上也能測）：影像 → 模型輸入，模型輸出 → 偵測框。

前處理（letterbox）：等比例縮到 input_size × input_size，空出來的地方補灰色（114），跟 ultralytics 訓練時一樣。
可以先裁掉一部分（crop），偵測框再換回原本影像的像素。RealSense 1280×720 → 640×360，上下各補 140。

模型輸出有兩種格式（output_format 看輸出的形狀自己判斷）：
  zoo：rknn_model_zoo 的格式。FRC 的三個模型（PhotonVision 用的）、training/export_onnx.py 匯出的都是這種。
       每個尺度（stride 8、16、32）依序 2 或 3 個輸出（NCHW）：框 1×(4·reg_max)×H×W（DFL：左、上、右、下的距離各
       reg_max 格的分布，通常 16 格）、類別分數 1×nc×H×W（已經過 sigmoid）、分數總和 1×1×H×W（可以沒有，這裡不用）。
       解框在 CPU 上做，不放進模型：int8 量化時框和分數分開，才不會共用一組量化參數
  ultralytics：官方 export（format=onnx、rknn）的 1 個輸出 1×(4+nc)×N：框的中心、寬高（輸入影像的像素）＋類別分數。
       量化成 int8 時框座標（0–640）和分數（0–1）共用一組量化參數，分數會不準：轉 RKNN 一律用 zoo 格式
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np

PAD_VALUE = 114  # letterbox 補的灰色（ultralytics、rknn_model_zoo 都是 114）


@dataclass(frozen=True)
class Letterbox:
    """模型輸入的像素 → 原本影像的像素：x = (x_in − pad_x) / scale + crop_x（y 一樣）。"""

    scale: float
    pad_x: float
    pad_y: float
    crop_x: int = 0
    crop_y: int = 0

    def to_image(self, x, y):
        return (np.asarray(x) - self.pad_x) / self.scale + self.crop_x, (np.asarray(y) - self.pad_y) / self.scale + self.crop_y


def letterbox(rgb, size, crop=None):
    """RGB uint8 影像 → (size × size × 3 的模型輸入, Letterbox)。

    crop：(x, y, w, h) 只用這一塊（像素；超出影像的部分切掉），None = 整張。
    """
    x0 = y0 = 0
    if crop is not None:
        x, y, w, h = (int(c) for c in crop)
        x0, y0 = max(x, 0), max(y, 0)
        rgb = rgb[y0:min(y + h, rgb.shape[0]), x0:min(x + w, rgb.shape[1])]
    h, w = rgb.shape[:2]
    scale = min(size / w, size / h)
    nw, nh = max(1, round(w * scale)), max(1, round(h * scale))
    pad_x, pad_y = (size - nw) // 2, (size - nh) // 2
    out = np.full((size, size, 3), PAD_VALUE, np.uint8)
    # 縮小用 INTER_AREA（1280×720 → 640×360 剛好是 2×2 平均）
    interp = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR
    out[pad_y:pad_y + nh, pad_x:pad_x + nw] = rgb if (nw, nh) == (w, h) else cv2.resize(rgb, (nw, nh), interpolation=interp)
    return out, Letterbox(scale, float(pad_x), float(pad_y), x0, y0)


@dataclass(frozen=True)
class Detection:
    """一個偵測框（原本影像的像素）：左上 (x1, y1)、右下 (x2, y2)、分數、類別編號。"""

    x1: float
    y1: float
    x2: float
    y2: float
    score: float
    cls: int

    @property
    def u(self):
        return 0.5 * (self.x1 + self.x2)

    @property
    def v(self):
        return 0.5 * (self.y1 + self.y2)

    @property
    def width(self):
        return self.x2 - self.x1

    @property
    def height(self):
        return self.y2 - self.y1

    def to_list(self):
        """除錯 topic 用：[u, v, 寬, 高, 分數, 類別]。"""
        return [round(self.u, 1), round(self.v, 1), round(self.width, 1), round(self.height, 1),
                round(self.score, 3), self.cls]


def output_format(shapes):
    """模型輸出的形狀（list of tuple）→ 'zoo' 或 'ultralytics'；認不得就丟 ValueError。"""
    shapes = [tuple(int(d) for d in s) for s in shapes]
    if len(shapes) == 1 and len(shapes[0]) == 3 and shapes[0][0] == 1 and min(shapes[0][1:]) > 4:
        return 'ultralytics'
    if len(shapes) in (6, 9) and all(len(s) == 4 and s[0] == 1 for s in shapes):
        per = len(shapes) // 3
        branches = [shapes[i:i + per] for i in range(0, len(shapes), per)]
        if all(len({s[2:] for s in b}) == 1 and b[0][1] % 4 == 0 for b in branches):
            return 'zoo'
    raise ValueError(f'認不得的 YOLO 輸出形狀：{shapes}（支援 rknn_model_zoo 的 6／9 個輸出，或 ultralytics 的 1 個輸出）')


def decode_zoo(outputs, input_size, conf):
    """zoo 格式 → (框 N×4（模型輸入的像素，x1 y1 x2 y2）, 分數 N, 類別 N)，只留最高分 ≥ conf 的。"""
    per = len(outputs) // 3
    boxes, scores, classes = [], [], []
    for i in range(0, len(outputs), per):
        box, cls = np.asarray(outputs[i], np.float32), np.asarray(outputs[i + 1], np.float32)
        _, nc, h, w = cls.shape
        reg_max = box.shape[1] // 4
        s = cls.reshape(nc, h * w)
        best = s.max(axis=0)
        idx = np.flatnonzero(best >= conf)
        if idx.size == 0:
            continue
        # DFL：每一邊 reg_max 格做 softmax，取期望值 = 那一邊到格子中心的距離（格子數）
        d = box.reshape(4, reg_max, h * w)[:, :, idx]
        e = np.exp(d - d.max(axis=1, keepdims=True))
        dist = (e * np.arange(reg_max, dtype=np.float32)[None, :, None]).sum(axis=1) / e.sum(axis=1)
        gx, gy = idx % w + 0.5, idx // w + 0.5
        sx, sy = input_size / w, input_size / h
        boxes.append(np.stack([(gx - dist[0]) * sx, (gy - dist[1]) * sy, (gx + dist[2]) * sx, (gy + dist[3]) * sy], axis=1))
        scores.append(best[idx])
        classes.append(s[:, idx].argmax(axis=0))
    if not boxes:
        return np.zeros((0, 4), np.float32), np.zeros(0, np.float32), np.zeros(0, np.int64)
    return np.concatenate(boxes), np.concatenate(scores), np.concatenate(classes)


def decode_ultralytics(output, conf):
    """ultralytics 格式（1×(4+nc)×N）→ (框 N×4, 分數 N, 類別 N)，只留最高分 ≥ conf 的。"""
    a = np.asarray(output, np.float32)[0]
    if a.shape[0] > a.shape[1]:  # 有的匯出是 N×(4+nc)
        a = a.T
    s = a[4:]
    best = s.max(axis=0)
    idx = np.flatnonzero(best >= conf)
    cx, cy, w, h = a[:4, idx]
    return (np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], axis=1),
            best[idx], s[:, idx].argmax(axis=0))


def nms(boxes, scores, classes, iou):
    """每個類別各自做 NMS（重疊超過 iou 的只留分數高的），回傳留下來的索引（分數高到低）。"""
    order = np.argsort(-scores, kind='stable')
    keep = []
    area = np.maximum(boxes[:, 2] - boxes[:, 0], 0.0) * np.maximum(boxes[:, 3] - boxes[:, 1], 0.0)
    suppressed = np.zeros(len(scores), bool)
    for n, i in enumerate(order):
        if suppressed[i]:
            continue
        keep.append(int(i))
        rest = order[n + 1:]
        rest = rest[~suppressed[rest] & (classes[rest] == classes[i])]
        if rest.size == 0:
            continue
        xx1 = np.maximum(boxes[i, 0], boxes[rest, 0])
        yy1 = np.maximum(boxes[i, 1], boxes[rest, 1])
        xx2 = np.minimum(boxes[i, 2], boxes[rest, 2])
        yy2 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.maximum(xx2 - xx1, 0.0) * np.maximum(yy2 - yy1, 0.0)
        overlap = inter / np.maximum(area[i] + area[rest] - inter, 1e-9)
        suppressed[rest[overlap > iou]] = True
    return keep


@dataclass(frozen=True)
class DetectParams:
    """後處理的參數（tel_vision_bringup/config/yolo_aim.yaml）★ 有 TEL 模型後用驗證集調。"""

    conf_threshold: float = 0.4  # 分數至少這麼多
    nms_iou: float = 0.5         # 同一類重疊超過這個只留一個
    max_detections: int = 50     # 最多留幾個（分數高的先留）


def postprocess(outputs, fmt, lb, input_size, image_size, params=DetectParams()):
    """模型輸出 → Detection 的 list（原本影像的像素、切在影像範圍內，分數高到低）。

    fmt：output_format() 的結果；lb：letterbox() 回傳的 Letterbox；image_size：原本影像的 (寬, 高)。
    """
    if fmt == 'zoo':
        boxes, scores, classes = decode_zoo(outputs, input_size, params.conf_threshold)
    else:
        boxes, scores, classes = decode_ultralytics(outputs[0], params.conf_threshold)
    if len(scores) == 0:
        return []
    keep = nms(boxes, scores, classes, params.nms_iou)[:params.max_detections]
    x1, y1 = lb.to_image(boxes[keep, 0], boxes[keep, 1])
    x2, y2 = lb.to_image(boxes[keep, 2], boxes[keep, 3])
    w, h = image_size
    x1, x2 = np.clip(x1, 0.0, w), np.clip(x2, 0.0, w)
    y1, y2 = np.clip(y1, 0.0, h), np.clip(y2, 0.0, h)
    return [Detection(float(a), float(b), float(c), float(d), float(scores[k]), int(classes[k]))
            for a, b, c, d, k in zip(x1, y1, x2, y2, keep) if c > a and d > b]


def zoo_outputs_for(boxes, classes, nc, input_size, strides=(8, 16, 32), reg_max=16, score=0.9, with_sum=True):
    """（測試、合成用）反過來做：給模型輸入像素的框，產生一組 zoo 格式的輸出，解回來會得到同樣的框。

    每個框放在中心所在的格子；只放在 stride 最小、而且四邊距離都在 reg_max − 1 格以內的尺度。DFL 的分布用相鄰兩格
    線性分配（期望值剛好等於距離）。
    """
    outs = []
    placed = [False] * len(boxes)
    for stride in strides:
        g = input_size // stride
        box = np.full((1, 4 * reg_max, g, g), -20.0, np.float32)
        cls = np.full((1, nc, g, g), 0.0, np.float32)
        for k, ((x1, y1, x2, y2), c) in enumerate(zip(boxes, classes)):
            if placed[k]:
                continue
            gx, gy = int((x1 + x2) / 2 // stride), int((y1 + y2) / 2 // stride)
            cx, cy = gx + 0.5, gy + 0.5
            dist = [cx - x1 / stride, cy - y1 / stride, x2 / stride - cx, y2 / stride - cy]
            if not all(0.0 <= d <= reg_max - 1 for d in dist):
                continue
            placed[k] = True
            for side, d in enumerate(dist):
                lo = min(int(math.floor(d)), reg_max - 2)
                frac = d - lo
                # softmax 之後只有 lo、lo+1 兩格有值：logit 取 log(機率)
                for j, p in ((lo, 1.0 - frac), (lo + 1, frac)):
                    box[0, side * reg_max + j, gy, gx] = math.log(max(p, 1e-12))
            cls[0, c, gy, gx] = score
        outs.append(box)
        outs.append(cls)
        if with_sum:
            outs.append(np.clip(cls.sum(axis=1, keepdims=True), 0.0, 1.0))
    if not all(placed):
        raise ValueError('有框太大、放不進任何尺度')
    return outs
