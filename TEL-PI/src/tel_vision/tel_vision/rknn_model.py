"""RKNN 模型在 NPU 上跑（rknn-toolkit-lite2 的 RKNNLite；install.sh 第 8 步裝的，只有 Pi 上有）。

模型要用 rknn-toolkit2 轉（training/convert_rknn.py），版本跟 Pi 上的 librknnrt 一樣（models/README.md）。
輸入：input_size × input_size × 3 的 RGB uint8（NHWC），正規化（÷255）在模型裡（轉檔時的 mean／std）。
輸出：float32 的 numpy 陣列（NCHW），RKNNLite 已經從 int8 換回 float。
"""

# npu_core 參數 → RKNNLite 的 core_mask。RK3588 有 3 顆 NPU 核心；yolo11n 單顆約 23 ms（10/30 實測，含讀出輸出）
CORE_MASKS = {-1: 'NPU_CORE_AUTO', 0: 'NPU_CORE_0', 1: 'NPU_CORE_1', 2: 'NPU_CORE_2', 3: 'NPU_CORE_0_1_2'}


class RknnModel:

    def __init__(self, path, npu_core=0):
        if npu_core not in CORE_MASKS:
            raise ValueError(f'npu_core 要是 {sorted(CORE_MASKS)} 之一（-1 = 自動、3 = 三顆一起），不是 {npu_core}')
        from rknnlite.api import RKNNLite
        self._rknn = RKNNLite(verbose=False)
        if self._rknn.load_rknn(path) != 0:
            raise RuntimeError(f'載入 RKNN 模型失敗：{path}')
        if self._rknn.init_runtime(core_mask=getattr(RKNNLite, CORE_MASKS[npu_core])) != 0:
            self._rknn.release()
            raise RuntimeError(f'NPU 初始化失敗（{path}）：librknnrt 版本對不上、或沒有 /dev/dri 的權限（ros2 要在 video、render 群組）')

    def infer(self, img):
        """img：H×W×3 的 RGB uint8 → 模型輸出（list of numpy 陣列）。"""
        outs = self._rknn.inference(inputs=[img[None]])
        if outs is None:
            raise RuntimeError('NPU 推論失敗')
        return outs

    def close(self):
        self._rknn.release()
