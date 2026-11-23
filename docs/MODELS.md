# 相机模型与运行依赖

## 模型文件

集成视觉与 BALL2 配套视觉都携带六个文件：

| 模型描述 | 配套模型 | 用途 |
| --- | --- | --- |
| `model_11175.mud` | `model_11175_npu.axmodel`、`model_11175_vnpu.axmodel` | 彩球与靶标 |
| `hostage_yolo11s.mud` | `model_11135_npu.axmodel`、`model_11135_vnpu.axmodel` | 人质形状与桶等类别，具体标签见 mud |

模型来自用户原工作目录，文件哈希保存在 `source-manifest.json`。各视觉工程保持自己的相对目录，便于整项目部署；重复文件由 Git 对象存储去重。单文件均小于 100 MiB，本包不强制使用 Git LFS。

任务二 YOLO 入口的旧说明仍含颜色阈值算法历史。当前模块化及单文件跟踪入口均调用 `sdk.nn.YOLO11`，从设备 `/root/Model` 等目录查找 `model_11175.mud`。部署时请提供本表第一组三文件。

## 依赖

- 设备：MaixCAM2、与原模型兼容的 MaixPy SDK / YOLO11 加载接口、MaixVision。
- 主机检查：Python 3.10+ 标准库即可执行仓库审计。
- 相机模拟：NumPy；部分颜色、图像及任务三测试另需 OpenCV。
- STM32 主机测试：GCC，Windows 下部分测试通过 ctypes 加载 GCC 生成的 DLL，需要 Python 与 GCC 位数一致。
- STM32 固件：Keil MDK、ARM Compiler 5，本次编译工具版本记录在验证文档。

没有凭空补写训练过程、训练数据集或准确率。当前模型的原始训练许可证与可再分发授权未随目录提供，见 [第三方记录](../THIRD_PARTY_NOTICES.md)。
