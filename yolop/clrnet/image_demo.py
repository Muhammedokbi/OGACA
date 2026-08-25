import torch
import cv2
import numpy as np
from collections import OrderedDict
from clrnet.models.registry import build_net
from clrnet.utils.config import Config

def main():
    # --- AYARLAR ---
    config_path = 'configs/clrnet/clr_resnet18_tusimple.py'
    checkpoint_path = 'work_dirs/clr/r18_tusimple/20260701_102309_lr_1e-03_b_40/ckpt/69.pth'
    
    # 1. Konfigürasyonu Yükle ve Modeli Oluştur
    cfg = Config.fromfile(config_path)
    model = build_net(cfg).cuda().eval()
    
    # 2. Ağırlıkları Yükle
    checkpoint = torch.load(checkpoint_path, map_location='cuda')
    state_dict = checkpoint.get('net', checkpoint.get('model', checkpoint))
    
    new_state_dict = OrderedDict()
    for k, v in state_dict.items():
        name = k[7:] if k.startswith('module.') else k
        new_state_dict[name] = v
        
    model.load_state_dict(new_state_dict, strict=False)
    print("Model başarıyla yüklendi!")

    # 3. Görseli Hazırla
    src_img = cv2.imread('merve.jpg')
    img = cv2.resize(src_img, (cfg.img_w, cfg.img_h))
    
    mean = np.array([103.939, 116.779, 123.68], dtype=np.float32)
    img = (img.astype(np.float32) - mean)
    img_tensor = torch.from_numpy(img.transpose(2, 0, 1)).unsqueeze(0).cuda().float()

    # 4. Tahmin
    with torch.no_grad():
        output = model({'img': img_tensor})
        lanes = model.heads.get_lanes(output)[0]

    # 5. Görselleştirme (Filtreleme satırı kaldırıldı)
    vis_img = src_img.copy()
    for lane in lanes:
        # lane.points doğrudan koordinatları içerir
        points = lane.points
        pts = np.array(points, dtype=np.float32)
        
        # Orijinal boyuta ölçekle
        pts[:, 0] *= (src_img.shape[1] / cfg.img_w)
        pts[:, 1] *= (src_img.shape[0] / cfg.img_h)
        pts = pts.astype(np.int32)
        
        # Şerit çizimi
        for i in range(len(pts) - 1):
            if pts[i+1][0] > 0 and pts[i][0] > 0:
                cv2.line(vis_img, tuple(pts[i]), tuple(pts[i+1]), (0, 255, 0), 3)

    cv2.imwrite('output_serit_resim_fixed.jpg', vis_img)
    print("İşlem tamamlandı! Sonuç: output_serit_resim_fixed.jpg")

if __name__ == '__main__':
    main()
