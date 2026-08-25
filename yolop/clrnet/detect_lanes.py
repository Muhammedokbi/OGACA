"""
CLRNet ile fotograftaki seritleri tespit edip cizen script.
"""

import argparse
import os
import cv2
import torch
from typing import Optional  # Hata buradaki import ile duzeltildi

from clrnet.utils.config import Config
from clrnet.models.registry import build_net
from clrnet.utils.net_utils import load_network
from clrnet.datasets.process import Process

MODEL_INFO = {
    "culane": dict(config="configs/clrnet/clr_resnet101_culane.py"),
    "llamas": dict(config="configs/clrnet/clr_resnet18_llamas.py"),
    "tusimple": dict(config="configs/clrnet/clr_resnet18_tusimple.py"),
}

# Her serit icin farkli renk (BGR)
LANE_COLORS = [
    (0, 0, 255),
    (0, 255, 0),
    (255, 0, 0),
    (0, 255, 255),
    (255, 0, 255),
    (255, 255, 0),
    (0, 128, 255),
    (255, 128, 0),
]


def build_model(dataset: str, weight_path: str, device: str, conf_threshold: Optional[float]):
    # conf_threshold: float | None yerine Optional[float] kullanildi
    if dataset not in MODEL_INFO:
        raise ValueError(f"Bilinmeyen dataset: {dataset}")
    cfg_path = MODEL_INFO[dataset]["config"]
    if not os.path.exists(cfg_path):
        raise FileNotFoundError(
            f"Config dosyasi bulunamadi: {cfg_path}\n"
            "Bu scripti CLRNet repo kokunde calistirdigindan emin ol."
        )

    cfg = Config.fromfile(cfg_path)
    cfg.gpus = 1 if device == "cuda" else 0

    if conf_threshold is not None and hasattr(cfg, "test_parameters"):
        cfg.test_parameters.conf_threshold = conf_threshold

    net = build_net(cfg)
    net = net.to(device)
    net.eval()

    load_network(net, weight_path)
    return net, cfg


def preprocess(image_path: str, cfg):
    ori_img = cv2.imread(image_path)
    if ori_img is None:
        raise FileNotFoundError(f"Fotograf okunamadi: {image_path}")

    cut_height = getattr(cfg, "cut_height", 0)
    img = ori_img[cut_height:, :, :] if cut_height else ori_img

    process = Process(cfg.val_process, cfg)
    sample = process({"img": img, "lanes": []})
    img_tensor = sample["img"].unsqueeze(0)
    return ori_img, img_tensor, cut_height


def draw_lanes(ori_img, lanes, cfg, cut_height: int):
    out = ori_img.copy()

    for idx, lane in enumerate(lanes):
        color = LANE_COLORS[idx % len(LANE_COLORS)]
        points = lane.to_array(cfg) if hasattr(lane, "to_array") else lane

        pts = []
        for x, y in points:
            if x <= 0 or y <= 0:
                continue
            pts.append((int(round(x)), int(round(y)) + cut_height))

        for i in range(1, len(pts)):
            cv2.line(out, pts[i - 1], pts[i], color, thickness=5)
        for p in pts:
            cv2.circle(out, p, 3, color, -1)

    return out


def main():
    parser = argparse.ArgumentParser(description="CLRNet ile serit tespiti")
    parser.add_argument("--image", required=True, help="Girdi fotografi")
    parser.add_argument(
        "--dataset",
        required=True,
        choices=list(MODEL_INFO.keys()),
        help="culane, llamas veya tusimple",
    )
    parser.add_argument("--weight", required=True, help="Ilgili .pth dosyasi")
    parser.add_argument("--output", default="output.jpg", help="Cikti dosyasi")
    parser.add_argument(
        "--device",
        default="cuda" if torch.cuda.is_available() else "cpu",
        help="cuda veya cpu",
    )
    parser.add_argument(
        "--conf-threshold",
        type=float,
        default=None,
        help="Guven esigini override et (orn. 0.2). Bos birakilirsa config'in varsayilani kullanilir.",
    )
    parser.add_argument("--debug", action="store_true", help="Ic bilgileri yazdir")
    args = parser.parse_args()

    print(f"[1/3] Model yukleniyor ({args.dataset}, {args.device}) ...")
    net, cfg = build_model(args.dataset, args.weight, args.device, args.conf_threshold)

    if args.debug:
        print("---- CFG bilgileri ----")
        for k in ["ori_img_h", "ori_img_w", "img_h", "img_w", "cut_height"]:
            print(f"  {k} = {getattr(cfg, k, 'YOK')}")
        print(f"  test_parameters = {getattr(cfg, 'test_parameters', 'YOK')}")

    print("[2/3] Fotograf hazirlaniyor ve tahmin yapiliyor ...")
    ori_img, img_tensor, cut_height = preprocess(args.image, cfg)
    if args.debug:
        print(f"  orijinal foto boyutu (h,w) = {ori_img.shape[:2]}")
        print(f"  cut_height uygulandi = {cut_height}")
        print(f"  modele giden tensor boyutu = {tuple(img_tensor.shape)}")

    img_tensor = img_tensor.to(args.device)

    with torch.no_grad():
        output = net(img_tensor)
        lanes = net.heads.get_lanes(output)[0]

    print(f"[3/3] {len(lanes)} serit bulundu, ciziliyor ve kaydediliyor ...")
    result = draw_lanes(ori_img, lanes, cfg, cut_height)
    cv2.imwrite(args.output, result)

    print(f"Bitti. Sonuc kaydedildi: {args.output}")
    if len(lanes) == 0:
        print(
            "\nHic serit bulunamadi. Denenebilecekler:\n"
            "  1) --conf-threshold 0.2 gibi daha dusuk bir deger dene\n"
            "  2) --debug ekleyip ham boyut/esik bilgilerini kontrol et\n"
            "  3) Fotografin net, filtresiz, gunduz vakti duz bir yol\n"
            "     goruntusu oldugundan emin ol."
        )


if __name__ == "__main__":
    main()
