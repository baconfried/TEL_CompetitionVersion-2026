import numpy as np
import pytest

from tel_vision.yolo_detect import (DetectParams, Detection, Letterbox, decode_ultralytics, decode_zoo, letterbox, nms,
                                    output_format, postprocess, zoo_outputs_for)


def test_letterbox_realsense_frame():
    rgb = np.zeros((720, 1280, 3), np.uint8)
    rgb[:, :640] = 200  # 左半邊亮
    img, lb = letterbox(rgb, 640)
    assert img.shape == (640, 640, 3) and img.dtype == np.uint8
    assert (lb.scale, lb.pad_x, lb.pad_y) == (0.5, 0.0, 140.0)
    assert img[0, 0, 0] == 114 and img[639, 639, 0] == 114  # 上下補灰色
    assert img[320, 100, 0] == 200 and img[320, 500, 0] == 0
    # 模型輸入的中心 → 原本影像的中心
    x, y = lb.to_image(320.0, 320.0)
    assert (x, y) == pytest.approx((640.0, 360.0))


def test_letterbox_crop_maps_back():
    rgb = np.zeros((720, 1280, 3), np.uint8)
    rgb[300:310, 700:710] = 255
    img, lb = letterbox(rgb, 640, crop=(320, 0, 640, 720))  # 中間 640×720
    assert lb.crop_x == 320 and lb.scale == pytest.approx(640 / 720)
    ys, xs = np.nonzero(img[..., 0] > 128)
    x, y = lb.to_image(xs.mean() + 0.5, ys.mean() + 0.5)
    assert (x, y) == pytest.approx((705.0, 305.0), abs=1.0)


def test_letterbox_crop_outside_image_is_cut():
    img, lb = letterbox(np.zeros((720, 1280, 3), np.uint8), 640, crop=(-100, 600, 400, 400))
    assert (lb.crop_x, lb.crop_y) == (0, 600)  # 只剩 300×120
    assert lb.scale == pytest.approx(640 / 300)


BOXES = np.array([[100.0, 120.0, 130.0, 160.0],   # 小框（stride 8）
                  [300.0, 200.0, 420.0, 330.0],   # 中框（stride 16 以上）
                  [50.0, 400.0, 600.0, 630.0]])   # 大框（stride 32）
CLASSES = [1, 0, 1]


@pytest.mark.parametrize('with_sum', [True, False])
def test_zoo_round_trip(with_sum):
    outs = zoo_outputs_for(BOXES, CLASSES, nc=2, input_size=640, with_sum=with_sum)
    assert len(outs) == (9 if with_sum else 6)
    assert output_format([o.shape for o in outs]) == 'zoo'
    boxes, scores, classes = decode_zoo(outs, 640, conf=0.5)
    order = np.argsort(boxes[:, 0] + boxes[:, 1])
    got = {tuple(np.round(b, 3)): int(c) for b, c in zip(boxes[order], classes[order])}
    assert len(got) == 3
    for b, c in zip(BOXES, CLASSES):
        match = [k for k in got if np.allclose(k, b, atol=1e-2)]
        assert match and got[match[0]] == c
    np.testing.assert_allclose(scores, 0.9, atol=1e-6)


def test_zoo_conf_threshold():
    outs = zoo_outputs_for(BOXES, CLASSES, nc=2, input_size=640, score=0.3)
    assert len(decode_zoo(outs, 640, conf=0.4)[0]) == 0
    assert len(decode_zoo(outs, 640, conf=0.25)[0]) == 3


def test_postprocess_maps_to_image_pixels():
    # 原本影像（1280×720）的框 → 模型輸入 → zoo 輸出 → 解回原本的像素
    lb = Letterbox(0.5, 0.0, 140.0)
    img_boxes = np.array([[600.0, 180.0, 640.0, 225.0], [900.0, 450.0, 980.0, 530.0]])
    in_boxes = img_boxes * 0.5 + np.array([0.0, 140.0, 0.0, 140.0])
    outs = zoo_outputs_for(in_boxes, [0, 0], nc=1, input_size=640)
    dets = postprocess(outs, 'zoo', lb, 640, (1280, 720))
    assert len(dets) == 2
    got = sorted([(d.x1, d.y1, d.x2, d.y2) for d in dets])
    np.testing.assert_allclose(got, img_boxes, atol=0.05)
    d = min(dets, key=lambda d: d.x1)
    assert (d.u, d.v, d.width, d.height) == pytest.approx((620.0, 202.5, 40.0, 45.0), abs=0.05)


def test_postprocess_clips_to_image():
    lb = Letterbox(0.5, 0.0, 140.0)
    outs = zoo_outputs_for(np.array([[600.0, 130.0, 660.0, 170.0]]), [0], nc=1, input_size=640)  # 上緣超出影像
    (d,) = postprocess(outs, 'zoo', lb, 640, (1280, 720))
    assert d.y1 == 0.0 and d.y2 == pytest.approx(60.0, abs=0.05)


def test_nms_per_class():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [0, 0, 10, 10], [50, 50, 60, 60]], np.float32)
    scores = np.array([0.9, 0.8, 0.7, 0.6], np.float32)
    classes = np.array([0, 0, 1, 0])
    # 第 1 個框被第 0 個蓋掉；第 2 個類別不同，留著
    assert nms(boxes, scores, classes, 0.5) == [0, 2, 3]
    assert nms(boxes, scores, classes, 0.9) == [0, 1, 2, 3]


def test_postprocess_nms_and_max_detections():
    boxes = np.array([[100.0, 100.0, 140.0, 140.0], [300.0, 100.0, 340.0, 140.0], [500.0, 100.0, 540.0, 140.0]])
    outs = zoo_outputs_for(boxes, [0, 0, 0], nc=1, input_size=640)
    lb = Letterbox(1.0, 0.0, 0.0)
    assert len(postprocess(outs, 'zoo', lb, 640, (640, 640))) == 3
    assert len(postprocess(outs, 'zoo', lb, 640, (640, 640), DetectParams(max_detections=2))) == 2


def test_ultralytics_format():
    nc, n = 2, 100
    a = np.zeros((1, 4 + nc, n), np.float32)
    a[0, :4, 7] = [320.0, 240.0, 40.0, 20.0]  # 中心、寬高
    a[0, 4 + 1, 7] = 0.8
    a[0, 4, 9] = 0.1  # 太低分
    assert output_format([a.shape]) == 'ultralytics'
    boxes, scores, classes = decode_ultralytics(a, conf=0.4)
    np.testing.assert_allclose(boxes, [[300.0, 230.0, 340.0, 250.0]])
    assert scores.tolist() == pytest.approx([0.8]) and classes.tolist() == [1]
    # N×(4+nc) 的排法也可以
    boxes2, _, _ = decode_ultralytics(a.transpose(0, 2, 1), conf=0.4)
    np.testing.assert_allclose(boxes2, boxes)
    dets = postprocess([a], 'ultralytics', Letterbox(1.0, 0.0, 0.0), 640, (640, 640))
    assert len(dets) == 1 and dets[0].cls == 1


@pytest.mark.parametrize('shapes', [
    [(1, 3, 640, 640)],
    [(1, 64, 80, 80)] * 4,
    [(1, 64, 80, 80), (1, 1, 40, 40)] * 3,  # 同一個尺度的大小不一樣
])
def test_output_format_rejects_unknown(shapes):
    with pytest.raises(ValueError):
        output_format(shapes)


def test_detection_to_list():
    d = Detection(10.0, 20.0, 30.0, 60.0, 0.87654, 1)
    assert d.to_list() == [20.0, 40.0, 20.0, 40.0, 0.877, 1]
