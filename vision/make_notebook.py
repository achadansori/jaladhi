#!/usr/bin/env python3
"""Writes train_yolov8n_colab.ipynb and packs the dataset in parts of 4 MB (large files do not get
through the browser upload in one piece).
"""

import json
import pathlib
import shutil

HERE = pathlib.Path(__file__).resolve().parent

CELLS = [
    ("markdown", """# Jaladhi: train YOLOv8n for the classes *boat*, *head* and *buoy*
Classes, the 70/20/10 split of the data and the settings follow the Jaladhi paper: 100 epochs,
batch 16, lr 0.01, and only horizontal flips, random crops and small rotations as augmentation. The
pictures come from Gazebo (`vision/make_dataset.py`), they are not photos of a real sea.

1. Runtime > Change runtime type > T4 GPU.
2. Upload every `dataset.zip.*` to the Files panel.
3. Runtime > Run all."""),
    ("code", """%pip -q install ultralytics onnx onnxslim onnxruntime
!nvidia-smi -L
!cat /content/dataset.zip.* > /content/dataset.zip && rm -rf /content/dataset
!unzip -q -o /content/dataset.zip -d /content/dataset
import pathlib, re
yaml = pathlib.Path('/content/dataset/data.yaml')
yaml.write_text(re.sub(r'^path: .*', 'path: /content/dataset', yaml.read_text(), flags=re.M))
print(yaml.read_text())
for s in ('train', 'val', 'test'):
    print(s, len(list(pathlib.Path(f'/content/dataset/images/{s}').glob('*.jpg'))))"""),
    ("code", """from ultralytics import YOLO
model = YOLO('yolov8n.pt')
model.train(
    data=str(yaml), epochs=100, batch=16, imgsz=640, optimizer='SGD', lr0=0.01, patience=100,
    cache='ram', seed=0,
    # the augmentation of the paper
    fliplr=0.5, scale=0.5, translate=0.1, degrees=5.0,
    mosaic=0.0, hsv_h=0.0, hsv_s=0.0, hsv_v=0.0, erasing=0.0, auto_augment=None,
    project='/content/results', name='train', exist_ok=True)"""),
    ("code", """import json, shutil
best = YOLO('/content/results/train/weights/best.pt')
rows = {}
for split in ('val', 'test'):
    r = best.val(data=str(yaml), split=split, imgsz=640, project='/content/results', name=split,
                 exist_ok=True, plots=True)
    b = r.box
    rows[split] = {
        n: dict(P=float(b.p[i]), R=float(b.r[i]), F1=float(b.f1[i]), AP50=float(b.ap50[i]),
                AP50_95=float(b.ap[i]))
        for i, n in enumerate(['boat', 'head', 'buoy'])}
    rows[split]['all'] = dict(P=float(b.mp), R=float(b.mr), F1=float(b.f1.mean()),
                              AP50=float(b.map50), AP50_95=float(b.map))
json.dump(rows, open('/content/results/metrics.json', 'w'), indent=1)
for s, q in rows.items():
    for n, v in q.items():
        print(f'{s:5s} {n:6s}', '  '.join(f'{k} {x:.3f}' for k, x in v.items()))"""),
    ("code", """import torch
# 1) the usual export
path = best.export(format='onnx', imgsz=(384, 640), opset=12, simplify=True, dynamic=False)
shutil.copy(path, '/content/results/jaladhi_yolov8n.onnx')
# 2) the three raw outputs of the network, which the old OpenCV 4.6 of Ubuntu 24.04 can also run
net = YOLO('/content/results/train/weights/best.pt').model.float().fuse().eval().cpu()
head = net.model[-1]
class Raw(torch.nn.Module):
    def forward(self, x):
        y = []
        for m in net.model[:-1]:
            if m.f != -1:
                x = y[m.f] if isinstance(m.f, int) else [x if j == -1 else y[j] for j in m.f]
            x = m(x)
            y.append(x if m.i in net.save else None)
        return tuple(torch.cat((head.cv2[i](y[j]), head.cv3[i](y[j])), 1)
                     for i, j in enumerate(head.f))
torch.onnx.export(
    Raw(), torch.zeros(1, 3, 384, 640), '/content/results/jaladhi_yolov8n_raw.onnx',
    opset_version=12, input_names=['images'], output_names=['p3', 'p4', 'p5'], dynamo=False)
import onnxruntime as ort
for f in ('jaladhi_yolov8n.onnx', 'jaladhi_yolov8n_raw.onnx'):
    s = ort.InferenceSession('/content/results/' + f, providers=['CPUExecutionProvider'])
    print(f, [(o.name, o.shape) for o in s.get_outputs()])"""),
    ("code", """# everything that vision/ needs, in one file
import os
os.chdir('/content')
keep = [
    'metrics.json', 'jaladhi_yolov8n.onnx', 'jaladhi_yolov8n_raw.onnx',
    'train/weights/best.pt', 'train/results.csv', 'train/results.png', 'train/args.yaml',
    'test/confusion_matrix.png', 'test/BoxPR_curve.png', 'test/BoxF1_curve.png',
    'test/val_batch0_pred.jpg', 'test/val_batch0_labels.jpg']
pathlib.Path('/content/download').mkdir(exist_ok=True)
for k in keep:
    p = pathlib.Path('/content/results') / k
    if p.exists():
        shutil.copy(p, '/content/download/' + k.replace('/', '_'))
shutil.make_archive('/content/yolov8n_jaladhi_results', 'zip', '/content/download')
print(os.path.getsize('/content/yolov8n_jaladhi_results.zip') / 1e6, 'MB')"""),
    ("code", """from google.colab import files
files.download('/content/yolov8n_jaladhi_results.zip')"""),
]


def main():
    cells = []
    for kind, text in CELLS:
        lines = text.splitlines(keepends=True)
        cells.append(
            dict(
                cell_type=kind,
                metadata={},
                source=lines,
                **({} if kind == "markdown" else dict(execution_count=None, outputs=[])),
            )
        )
    nb = dict(
        cells=cells,
        metadata=dict(
            accelerator="GPU",
            colab=dict(gpuType="T4", provenance=[]),
            kernelspec=dict(display_name="Python 3", name="python3"),
            language_info=dict(name="python"),
        ),
        nbformat=4,
        nbformat_minor=0,
    )
    (HERE / "train_yolov8n_colab.ipynb").write_text(json.dumps(nb, indent=1, ensure_ascii=False))
    if (HERE / "dataset").exists():
        out = HERE / "upload"
        shutil.rmtree(out, ignore_errors=True)
        out.mkdir()
        data = pathlib.Path(shutil.make_archive(str(out / "dataset"), "zip", HERE / "dataset"))
        raw = data.read_bytes()
        data.unlink()
        part = 4_000_000
        for i in range(0, len(raw), part):
            (out / f"dataset.zip.{i // part:02d}").write_bytes(raw[i:i + part])
        print(f"{len(raw) / 1e6:.1f} MB in {len(list(out.iterdir()))} parts")


if __name__ == "__main__":
    main()
