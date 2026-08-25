"""
CLRNet ile bir video dosyası üzerinde kare kare şerit tespiti yapar.
infer_single_image.py ile aynı model/ön işleme/görselleştirme mantığını
kullanır, tek fark girdi olarak video dosyasından kare okuması.

Kullanım:
    python infer_single_video.py configs/clrnet/clr_resnet18_llamas.py \
        --video path/to/video.mp4 \
        --load_from llamas_r18.pth \
        --savedir ./vis \
        --gpus 0

    # Sadece her 2. kareyi işlemek (daha hızlı ama daha az yumuşak) için:
        --frame_skip 2

    # İşlenirken pencerede canlı önizleme görmek için:
        --show
"""
import os
import os.path as osp
import time
import argparse

import cv2
import torch
import torch.backends.cudnn as cudnn

from clrnet.utils.config import Config
from clrnet.engine.runner import Runner
from clrnet.datasets.process import Process
from clrnet.utils.visualization import imshow_lanes


def build_runner(cfg_path, load_from, gpus, seed=0, work_dirs=None):
    os.environ["CUDA_VISIBLE_DEVICES"] = ','.join(str(gpu) for gpu in gpus)

    cfg = Config.fromfile(cfg_path)
    cfg.gpus = len(gpus)
    cfg.load_from = load_from
    cfg.resume_from = ''
    cfg.finetune_from = ''
    cfg.view = False
    cfg.seed = seed
    cfg.work_dirs = work_dirs if work_dirs else cfg.work_dirs

    cudnn.benchmark = True

    runner = Runner(cfg)
    runner.net.eval()

    processes = Process(cfg.val_process, cfg)
    return runner, processes, cfg


def preprocess_frame(frame, processes, cfg):
    """infer_single_image.py'deki preprocess ile aynı mantık, dosyadan
    okumak yerine doğrudan bir video karesi (numpy array) alır."""
    img = frame[cfg.cut_height:, :, :]
    sample = {'img': img, 'lanes': []}
    sample = processes(sample)
    sample['img'] = sample['img'].unsqueeze(0)
    return sample


def run_inference(runner, cfg, sample):
    data = {'img': sample['img'].cuda()}
    with torch.no_grad():
        output = runner.net(data)
        lanes = runner.net.module.heads.get_lanes(output)[0]
    lanes = [lane.to_array(cfg) for lane in lanes]
    return lanes


def main():
    args = parse_args()

    runner, processes, cfg = build_runner(
        args.config, args.load_from, args.gpus, args.seed, args.work_dirs)

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise FileNotFoundError(f'Video açılamadı: {args.video}')

    fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

    os.makedirs(args.savedir, exist_ok=True)
    out_path = osp.join(
        args.savedir,
        osp.splitext(osp.basename(args.video))[0] + '_lanes.mp4')

    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    writer = cv2.VideoWriter(out_path, fourcc, fps / max(args.frame_skip, 1),
                              (width, height))

    frame_idx = 0
    processed = 0
    t0 = time.time()

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        frame_idx += 1
        if frame_idx % args.frame_skip != 0:
            continue

        sample = preprocess_frame(frame, processes, cfg)
        lanes = run_inference(runner, cfg, sample)

        # imshow_lanes, verilen görseli (frame) yerinde (in-place) çizer.
        imshow_lanes(frame, lanes)

        writer.write(frame)
        processed += 1

        if args.show:
            cv2.imshow('CLRNet - Video', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        if processed % 20 == 0:
            elapsed = time.time() - t0
            print(f'{frame_idx}/{total_frames} kare işlendi '
                  f'({processed / elapsed:.1f} FPS ortalama)')

    cap.release()
    writer.release()
    if args.show:
        cv2.destroyAllWindows()

    print(f'Bitti. Çıktı video: {out_path}')


def parse_args():
    parser = argparse.ArgumentParser(
        description='CLRNet ile video dosyası üzerinde şerit tespiti')
    parser.add_argument('config', help='config dosya yolu')
    parser.add_argument('--video', required=True, help='video dosya yolu')
    parser.add_argument('--load_from', required=True,
                         help='model checkpoint dosyası (.pth)')
    parser.add_argument('--savedir', default='./vis_results',
                         help='çıktı videosunun kaydedileceği klasör')
    parser.add_argument('--frame_skip', type=int, default=1,
                         help='her N. kareyi işle (1 = tüm kareler)')
    parser.add_argument('--show', action='store_true',
                         help='işlerken pencerede canlı önizleme göster')
    parser.add_argument('--work_dirs', type=str, default=None)
    parser.add_argument('--gpus', nargs='+', type=int, default=[0])
    parser.add_argument('--seed', type=int, default=0)
    return parser.parse_args()


if __name__ == '__main__':
    main()
