"""
CLRNet ile bir video uzerinde serit (lane) tespiti yapip sonuclari ciziyor.

Kullanim:
    python lane_video_inference.py configs/clrnet/clr_resnet18_tusimple.py \
        --load_from work_dirs/clr/r18_tusimple/20260701_102309_lr_1e-03_b_40/ckpt/69.pth \
        --video girdi_video.mp4 \
        --output cikti_video.mp4 \
        --gpu 0

Not: Bu script Turoad/CLRNet tabanli reponuzun standart klasor yapisini
(clrnet.utils.config, clrnet.models.registry, clrnet.utils.net_utils) baz alir.
Eger import hatasi alirsaniz, `clrnet/engine/runner.py` dosyasina bakip
build_net / load_network fonksiyonlarinin tam yolunu kontrol edin; kendi
forkunuzda isimler/yollar hafifce farkli olabilir.
"""

import os
import argparse

import cv2
import numpy as np
import torch

from clrnet.utils.config import Config
from clrnet.models.registry import build_net
from clrnet.utils.net_utils import load_network


# Farkli seritleri ayirt etmek icin renkler (BGR)
LANE_COLORS = [
    (0, 0, 255),
    (0, 255, 0),
    (255, 0, 0),
    (0, 255, 255),
    (255, 0, 255),
    (255, 255, 0),
]


def preprocess_frame(frame, cfg):
    """Bir video karesini modelin bekledigi tensora cevirir.

    Egitim/validate sirasindaki pipeline ile ayni sirayi izler:
      1) Orijinal cozunurluge getir (cfg.ori_img_w / cfg.ori_img_h)
      2) Ust kismi kirp (cfg.cut_height)
      3) Model giris boyutuna resize et (cfg.img_w / cfg.img_h)
      4) img_norm ile normalize et (mean/std)
    """
    ori_h, ori_w = frame.shape[:2]

    if (ori_w, ori_h) != (cfg.ori_img_w, cfg.ori_img_h):
        frame_full = cv2.resize(frame, (cfg.ori_img_w, cfg.ori_img_h))
    else:
        frame_full = frame

    cropped = frame_full[cfg.cut_height:, :, :]
    resized = cv2.resize(cropped, (cfg.img_w, cfg.img_h), interpolation=cv2.INTER_CUBIC)

    img = resized.astype(np.float32)
    mean = np.array(cfg.img_norm['mean'], dtype=np.float32)
    std = np.array(cfg.img_norm['std'], dtype=np.float32)
    img = (img - mean) / std

    img = img.transpose(2, 0, 1)  # HWC -> CHW
    img_tensor = torch.from_numpy(img).float().unsqueeze(0)  # (1, C, H, W)

    return img_tensor, frame_full


def draw_lanes(frame, lanes, cfg, point_radius=4, line_thickness=2):
    """Tespit edilen Lane objelerini frame uzerine cizer."""
    for i, lane in enumerate(lanes):
        color = LANE_COLORS[i % len(LANE_COLORS)]
        points = lane.to_array(cfg)
        if points is None or len(points) == 0:
            continue
        points = points.astype(np.int32)

        for (x, y) in points:
            cv2.circle(frame, (int(x), int(y)), point_radius, color, -1)
        for j in range(1, len(points)):
            pt1 = tuple(points[j - 1])
            pt2 = tuple(points[j])
            cv2.line(frame, pt1, pt2, color, line_thickness)
    return frame


def build_model(cfg, load_from, device):
    net = build_net(cfg)
    net = net.to(device)
    net.eval()
    load_network(net, load_from)
    return net


def get_heads(net):
    """DataParallel/MMDataParallel sarmali varsa net.module uzerinden erisir."""
    return net.module.heads if hasattr(net, 'module') else net.heads


def main():
    parser = argparse.ArgumentParser(description='CLRNet video serit tespiti')
    parser.add_argument('config', help="Config dosyasi, orn: configs/clrnet/clr_resnet18_tusimple.py")
    parser.add_argument('--load_from', required=True, help='Egitilmis .pth checkpoint dosyasi')
    parser.add_argument('--video', required=True, help='Girdi video dosyasi')
    parser.add_argument('--output', default='output.mp4', help='Cikti video dosyasi')
    parser.add_argument('--gpu', default='0', help="Kullanilacak GPU id (CPU icin bos birakip --cpu kullanin)")
    parser.add_argument('--cpu', action='store_true', help='CPU ile calistir')
    parser.add_argument('--conf_threshold', type=float, default=None,
                         help='Belirtilirse test_parameters.conf_threshold degerini ezer')
    parser.add_argument('--nms_thres', type=float, default=None,
                         help='Belirtilirse test_parameters.nms_thres degerini ezer')
    parser.add_argument('--debug', action='store_true',
                         help='Her karede kac serit bulundugunu ve ornek koordinatlari yazdirir')
    args = parser.parse_args()

    if not args.cpu:
        os.environ['CUDA_VISIBLE_DEVICES'] = args.gpu
    device = torch.device('cuda' if (torch.cuda.is_available() and not args.cpu) else 'cpu')

    cfg = Config.fromfile(args.config)
    cfg.gpus = 1
    cfg.load_from = args.load_from

    if args.conf_threshold is not None:
        cfg.test_parameters['conf_threshold'] = args.conf_threshold
    if args.nms_thres is not None:
        cfg.test_parameters['nms_thres'] = args.nms_thres

    print(f'Model yukleniyor: {args.load_from}  (device={device})')
    net = build_model(cfg, args.load_from, device)
    heads = get_heads(net)

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise IOError(f'Video acilamadi: {args.video}')

    fps = cap.get(cv2.CAP_PROP_FPS) or 25
    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    out_writer = None
    frame_idx = 0

    with torch.no_grad():
        while True:
            ret, frame = cap.read()
            if not ret:
                break
            frame_idx += 1

            img_tensor, base_frame = preprocess_frame(frame, cfg)
            img_tensor = img_tensor.to(device)

            output = net({'img': img_tensor})
            lanes_batch = heads.get_lanes(output)
            lanes = lanes_batch[0]  # batch size = 1

            if args.debug:
                print(f'[DEBUG] Frame {frame_idx}: {len(lanes)} serit bulundu')
                if len(lanes) > 0:
                    pts = lanes[0].to_array(cfg)
                    print(f'[DEBUG]   ornek serit nokta sayisi: {len(pts)}, ilk 3 nokta: {pts[:3] if len(pts) else pts}')

            result_frame = draw_lanes(base_frame.copy(), lanes, cfg)

            if out_writer is None:
                h, w = result_frame.shape[:2]
                fourcc = cv2.VideoWriter_fourcc(*'mp4v')
                out_writer = cv2.VideoWriter(args.output, fourcc, fps, (w, h))

            out_writer.write(result_frame)

            if frame_idx % 50 == 0:
                print(f'{frame_idx}/{total_frames} kare islendi...')

    cap.release()
    if out_writer is not None:
        out_writer.release()

    print(f'Bitti. Cikti video: {args.output}')


if __name__ == '__main__':
    main()
