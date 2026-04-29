import torch
import struct

# 【核心修复】Windows 兼容 Linux 路径，彻底解决 PosixPath 报错
import pathlib
temp = pathlib.PosixPath
pathlib.PosixPath = pathlib.WindowsPath

# 选择设备
device = torch.device('cpu')

print("[INFO] 加载模型 best.pt ...")

# 加载模型（已修复所有报错）
ckpt = torch.load('best.pt', map_location=device, weights_only=False)
model = ckpt['model'].float().eval()

print("[INFO] 开始转换为 wts 文件...")

# 生成 TensorRT 可用的 wts
with open('yolov5.wts', 'w') as f:
    f.write(f'{len(model.state_dict().keys())}\n')
    for k, v in model.state_dict().items():
        vr = v.reshape(-1).cpu().numpy()
        f.write(f'{k} {len(vr)} ')
        for vv in vr:
            f.write(struct.pack('>f', float(vv)).hex() + ' ')
        f.write('\n')

print("✅ 转换完成！生成文件：yolov5.wts")