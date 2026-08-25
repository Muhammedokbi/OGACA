import os
import cv2
import torch
import torch.nn.parallel
import torch.backends.cudnn as cudnn
import argparse
import numpy as np
from clrnet.utils.config import Config
from clrnet.engine.runner import Runner

def parse_args():
    parser = argparse.ArgumentParser(description='CLRNet Train & Inference Script')
    parser.add_argument('config', help='train config file path')
    parser.add_argument('--work_dirs', type=str, default=None, help='work dirs')
    parser.add_argument('--load_from', default=None, help='the checkpoint file to load from')
    parser.add_argument('--resume_from', default=None, help='the checkpoint file to resume from')
    parser.add_argument('--finetune_from', default=None, help='the checkpoint file to resume from')
    parser.add_argument('--view', action='store_true', help='whether to view')
    parser.add_argument('--validate', action='store_true', help='whether to evaluate')
    parser.add_argument('--test', action='store_true', help='whether to test')
    parser.add_argument('--gpus', nargs='+', type=int, default=[0])
    parser.add_argument('--seed', type=int, default=0, help='random seed')
    
    # Yeni eklenen çıkarım (inference) parametreleri
    parser.add_argument('--image', type=str, default=None, help='Çıkarım yapılacak fotoğraf yolu')
    parser.add_argument('--video', type=str, default=None, help='Çıkarım yapılacak video yolu')
    parser.add_argument('--conf_thresh', type=float, default=0.40, help='Şerit çizim güven eşiği')
    
    args = parser.parse_args()
    return args

def run_image_inference(runner, args, cfg):
    print("\n" + "="*50)
    print("  Çıkarım Başlatılıyor (Coordinate Debug Modu)...  ")
    print("="*50)

    model = runner.net
    if args.load_from and hasattr(runner, 'load_model'):
        runner.load_model()
    model.eval()

    img_bgr = cv2.imread(args.image)
    if img_bgr is None: 
        print(f"[-] Hata: Görsel okunamadı: {args.image}")
        return

    height, width, _ = img_bgr.shape
    img_h = cfg.get('img_h', 320)
    img_w = cfg.get('img_w', 800)
    
    # ... (Önceki önişleme kodları aynı kalabilir) ...
    img = cv2.resize(img_bgr[cfg.get('cut_height', 0):, :, :], (img_w, img_h))
    img = (img.astype(np.float32) - np.array([103.939, 116.779, 123.68])) / np.array([1., 1., 1.])
    img = img.transpose(2, 0, 1)
    img_tensor = torch.from_numpy(img).unsqueeze(0).cuda().float()
    
    batch = {'img': img_tensor, 'img_metas': [{'img_shape': (img_h, img_w, 3), 'ori_shape': (height, width, 3)}]}

    with torch.no_grad():
        output = model(batch)
        if hasattr(model, 'module'): output = model.module.heads.get_lanes(output)
        else: output = model.heads.get_lanes(output)

    if output is not None and len(output) > 0:
        raw_lanes = output[0]
        print(f"[DEBUG] İlk şerit noktaları (ilk 5):")
        if hasattr(raw_lanes[0], 'points'):
            sample_points = raw_lanes[0].points
            print(sample_points[:5]) # Terminalde gelen veriyi kontrol et!
        
        colors = [(0, 255, 0), (0, 0, 255), (255, 0, 0), (255, 255, 0)]
        valid_lanes_count = 0

        for idx, lane in enumerate(raw_lanes):
            pts = lane.points if hasattr(lane, 'points') else lane
            pts = pts.cpu().numpy() if isinstance(pts, torch.Tensor) else pts

            pts_to_draw = []

            # CLRNet genellikle grid tabanlı çalışır, grid sayısını config'den almalısın
            # Eğer bilmiyorsan, varsayılan değer genelde 100'dür.
            num_griding = 100

            for pt in pts:
                # pt[1]: X koordinatı (normalize edilmiş)
                x = int(pt[1] * width)

                # pt[0]: Y koordinatı (grid indeksi)
                # Burayı, resmin yüksekliğine oranlayarak piksele çeviriyoruz
                y = int(pt[0] * (height / num_griding))

                pts_to_draw.append([x, y])

            pts_to_draw = np.array(pts_to_draw, dtype=np.int32)

            # Geçerli sınırların içindeki noktaları filtrele
            valid_pts = pts_to_draw[(pts_to_draw[:, 0] >= 0) & (pts_to_draw[:, 0] < width) &
                                    (pts_to_draw[:, 1] >= 0) & (pts_to_draw[:, 1] < height)]

            if len(valid_pts) > 2:
                # Çizimi yap
                cv2.polylines(img_bgr, [valid_pts], isClosed=False, color=(0, 255, 0), thickness=5)
                valid_lanes_count += 1
            
        cv2.imwrite(os.path.join(cfg.work_dirs, "output_image_detection.jpg"), img_bgr)
        print(f"[+] Çıktı kaydedildi.")

def main():
    args = parse_args()
    os.environ["CUDA_VISIBLE_DEVICES"] = ','.join(str(gpu) for gpu in args.gpus)

    cfg = Config.fromfile(args.config)
    cfg.gpus = len(args.gpus)
    cfg.load_from = args.load_from
    cfg.resume_from = args.resume_from
    cfg.finetune_from = args.finetune_from
    cfg.view = args.view
    cfg.seed = args.seed
    cfg.work_dirs = args.work_dirs if args.work_dirs else cfg.work_dirs

    cudnn.benchmark = True
    runner = Runner(cfg)

    # İş akışını kontrol et
    if args.validate:
        runner.validate()
    elif args.test:
        runner.test()
    elif args.image:
        run_image_inference(runner, args, cfg)
    else:
        runner.train()

if __name__ == '__main__':
    main()
