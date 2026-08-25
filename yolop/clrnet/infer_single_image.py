"""
CLRNet ile tek bir bağımsız fotoğraf üzerinde şerit tespiti (inference) yapar.
main.py --test'in yaptığı ön işleme / model / görselleştirme adımlarının
aynısını, bir test.txt / dataset listesi olmadan, tek bir görsel için uygular.

Kullanım:
    python infer_single_image.py configs/clrnet/clr_resnet18_llamas.py \
        --img path/to/photo.jpg \
        --load_from llamas_r18.pth \
        --savedir ./vis \
        --gpus 0

    # Bir klasördeki tüm görselleri işlemek için:
    python infer_single_image.py configs/clrnet/clr_resnet18_llamas.py \
        --img path/to/folder \
        --load_from llamas_r18.pth \
        --savedir ./vis \
        --gpus 0
"""
import os
import os.path as osp
import glob
import argparse

import cv2
import torch
import torch.backends.cudnn as cudnn

from clrnet.utils.config import Config
from clrnet.engine.runner import Runner
from clrnet.datasets.process import Process
from clrnet.utils.visualization import imshow_lanes


IMG_EXTS = ('.jpg', '.jpeg', '.png', '.bmp')


def get_image_paths(img_arg):
    if osp.isdir(img_arg):
        paths = []
        for ext in IMG_EXTS:
            paths.extend(glob.glob(osp.join(img_arg, f'*{ext}')))
            paths.extend(glob.glob(osp.join(img_arg, f'*{ext.upper()}')))
        return sorted(paths)
    return [img_arg]


def preprocess(img_path, processes, cfg):
    """BaseDataset.__getitem__ ile aynı ön işleme adımları (etiket olmadan)."""
    ori_img = cv2.imread(img_path)
    if ori_img is None:
        raise FileNotFoundError(f'Görsel okunamadı: {img_path}')

    img = ori_img[cfg.cut_height:, :, :]
    # 'lanes' anahtarı gerçek etiket olmasa bile GenerateLaneLine
    # (training=False modunda bile) sample içinde bu anahtarı arıyor,
    # bu yüzden boş liste veriyoruz.
    sample = {'img': img, 'lanes': []}
    sample = processes(sample)

    # Batch boyutu ekle
    sample['img'] = sample['img'].unsqueeze(0)
    return sample, ori_img


def main():
    args = parse_args()

    os.environ["CUDA_VISIBLE_DEVICES"] = ','.join(str(gpu) for gpu in args.gpus)

    cfg = Config.fromfile(args.config)
    cfg.gpus = len(args.gpus)
    cfg.load_from = args.load_from
    cfg.resume_from = ''
    cfg.finetune_from = ''
    cfg.view = False
    cfg.seed = args.seed
    cfg.work_dirs = args.work_dirs if args.work_dirs else cfg.work_dirs

    cudnn.benchmark = True

    # Runner, ağı kurar ve checkpoint'i yükler (aynı main.py'deki gibi)
    runner = Runner(cfg)
    runner.net.eval()

    # Aynı val/test ön işleme pipeline'ı (resize, normalize, to-tensor vb.)
    processes = Process(cfg.val_process, cfg)

    os.makedirs(args.savedir, exist_ok=True)

    img_paths = get_image_paths(args.img)
    if not img_paths:
        raise ValueError(f'İşlenecek görsel bulunamadı: {args.img}')

    for img_path in img_paths:
        print(f'İşleniyor: {img_path}')
        sample, ori_img = preprocess(img_path, processes, cfg)

        data = {'img': sample['img'].cuda()}

        with torch.no_grad():
            output = runner.net(data)
            lanes = runner.net.module.heads.get_lanes(output)[0]

        lanes = [lane.to_array(cfg) for lane in lanes]

        out_file = osp.join(args.savedir, osp.basename(img_path))
        imshow_lanes(ori_img, lanes, out_file=out_file)
        print(f'Kaydedildi: {out_file}')


def parse_args():
    parser = argparse.ArgumentParser(
        description='CLRNet ile tek/bağımsız fotoğraf üzerinde inference')
    parser.add_argument('config', help='config dosya yolu')
    parser.add_argument('--img', required=True,
                         help='fotoğraf dosyası veya fotoğrafları içeren klasör')
    parser.add_argument('--load_from', required=True,
                         help='model checkpoint dosyası (.pth)')
    parser.add_argument('--savedir', default='./vis_results',
                         help='çıktı görsellerinin kaydedileceği klasör')
    parser.add_argument('--work_dirs', type=str, default=None)
    parser.add_argument('--gpus', nargs='+', type=int, default=[0])
    parser.add_argument('--seed', type=int, default=0)
    return parser.parse_args()


if __name__ == '__main__':
    main()
