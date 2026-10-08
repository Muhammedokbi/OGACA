import argparse
import time
from pathlib import Path
import cv2
import torch
import numpy as np

from lane_detection.temporal import TemporalBlender
from lane_detection.video_source import WebcamSource, ZedSource

from utils.utils import \
    time_synchronized, select_device, increment_path, \
    scale_coords, xyxy2xywh, non_max_suppression, split_for_trace_model, \
    driving_area_mask, lane_line_mask, plot_one_box, show_seg_result, \
    AverageMeter, \
    LoadImages, letterbox


# ─────────────────────────────────────────────
#  ARGPARSE
# ─────────────────────────────────────────────
def make_parser():
    parser = argparse.ArgumentParser()
    parser.add_argument('--weights',      nargs='+', type=str,   default='data/weights/yolopv2.pt')
    parser.add_argument('--source',       type=str,              default='data/example.jpg')
    parser.add_argument('--img-size',     type=int,              default=640)
    parser.add_argument('--conf-thres',   type=float,            default=0.3)
    parser.add_argument('--iou-thres',    type=float,            default=0.45)
    parser.add_argument('--device',       default='0')
    parser.add_argument('--save-conf',    action='store_true')
    parser.add_argument('--save-txt',     action='store_true')
    parser.add_argument('--nosave',       action='store_true')
    parser.add_argument('--classes',      nargs='+', type=int)
    parser.add_argument('--agnostic-nms', action='store_true')
    parser.add_argument('--project',      default='runs/detect')
    parser.add_argument('--name',         default='exp')
    parser.add_argument('--exist-ok',     action='store_true')
    # ── Yeni parametreler ──────────────────────────────
    parser.add_argument('--temporal-window', type=int, default=5,
                        help='Temporal blending için kaç kare biriktirileceği (varsayılan: 5)')
    parser.add_argument('--warmup-frames',   type=int, default=3,
                        help='Model ısınana kadar atlanacak kare sayısı')
    return parser


# ─────────────────────────────────────────────
#  SERIT KONUMU: kesik cizgi hangi tarafta?
# ─────────────────────────────────────────────
# Kesikli cizgi bosluklu oldugu icin dikey araligindaki satirlarin sadece bir
# kismini kaplar; duz (solid) cizgi ise araligi neredeyse tamamen doldurur.
# "Kaplama orani" (mask iceren satir sayisi / toplam dikey aralik) bu yuzden
# kesikli/duz ayrimi icin baglanti bileseni saymaktan daha stabildir.
LINE_COVERAGE_ESIK = 0.7   # bunun altinda -> kesikli, ustunde/esit -> duz
LINE_MIN_PIXELS = 25       # bu kadar az piksel varsa taraf icin karar verilmez


def _serit_tarafi_kesikli_mi(mask_side: np.ndarray):
    """mask_side (H,W) 0/1 dizisi. Yeterli veri yoksa None, kesikliyse True,
    duzse False doner."""
    ys = np.nonzero(mask_side)[0]
    if len(ys) < LINE_MIN_PIXELS:
        return None
    y_min, y_max = ys.min(), ys.max()
    span = y_max - y_min + 1
    if span < 10:
        return None
    coverage = len(np.unique(ys)) / span
    return coverage < LINE_COVERAGE_ESIK


def serit_konumu_belirle(ll_mask: np.ndarray, roi_ust_oran: float = 0.45):
    """Araca yakin (alt) bolgede sol/sag yari icin kesikli/duz karari verir.
    Donen deger: "SAGDASIN" (kesik cizgi solda), "SOLDASIN" (kesik cizgi
    sagda) ya da yeterli veri yoksa None."""
    h, w = ll_mask.shape[:2]
    y0 = int(h * roi_ust_oran)
    mid = w // 2
    sol = ll_mask[y0:, :mid]
    sag = ll_mask[y0:, mid:]

    sol_kesikli = _serit_tarafi_kesikli_mi(sol)
    sag_kesikli = _serit_tarafi_kesikli_mi(sag)

    if sol_kesikli is True and sag_kesikli is not True:
        return "SAGDASIN"
    if sag_kesikli is True and sol_kesikli is not True:
        return "SOLDASIN"
    return None


# ─────────────────────────────────────────────
#  DETECT
# ─────────────────────────────────────────────
def detect():
    source, weights, save_txt, imgsz = opt.source, opt.weights, opt.save_txt, opt.img_size
    save_img = not opt.nosave and not str(source).endswith('.txt')

    save_dir = Path(increment_path(Path(opt.project) / opt.name, exist_ok=opt.exist_ok))
    (save_dir / 'labels' if save_txt else save_dir).mkdir(parents=True, exist_ok=True)

    inf_time   = AverageMeter()
    waste_time = AverageMeter()
    nms_time   = AverageMeter()

    stride = 32
    if isinstance(weights, list):
        weights = weights[0]
    model  = torch.jit.load(weights)
    device = select_device(opt.device)
    half   = device.type != 'cpu'
    model  = model.to(device)
    if half:
        model.half()
    model.eval()

    vid_path, vid_writer = None, None

    # ── Veri yükleyici seçimi ─────────────────────────
    # "zed" veya "zed:<seri_no>" -> serit_zed.py uzerinden ZED kamera (canli).
    if str(source).lower() == "zed" or str(source).lower().startswith("zed:"):
        serial = None
        if ":" in str(source):
            serial_str = str(source).split(":", 1)[1]
            serial = int(serial_str) if serial_str else None
        dataset = ZedSource(serial_number=serial, image_size=imgsz, stride=stride)
    elif str(source).isnumeric():
        dataset = WebcamSource(source, image_size=imgsz, stride=stride)
    else:
        dataset = LoadImages(source, img_size=imgsz, stride=stride)

    # GPU ısınma geçişi
    if device.type != 'cpu':
        model(torch.zeros(1, 3, imgsz, imgsz).to(device).type_as(next(model.parameters())))

    # ── Temporal blender ─────────────────────────────
    blender = TemporalBlender(window=opt.temporal_window)

    # FPS sayacı için değişkenler
    fps_counter   = 0
    fps_display   = 0.0
    fps_last_time = time.time()

    # Isinma sadece video/webcam akisinda anlamli (GPU pipeline'i isitir).
    # Tek/sadece resim kaynaginda toplam kare sayisi warmup_frames'ten az
    # olabilir ve butun kareler isinmaya harcanip hicbir cikti kaydedilmezdi.
    is_image_only = isinstance(dataset, LoadImages) and not any(dataset.video_flag)
    warmup_frames = 0 if is_image_only else opt.warmup_frames
    t0 = time.time()

    for path, img, im0s, vid_cap in dataset:

        # ── Isınma kareleri: modele gönder ama gösterme ──
        if warmup_frames > 0:
            warmup_frames -= 1
            img_t = torch.from_numpy(img).to(device)
            img_t = img_t.half() if half else img_t.float()
            img_t /= 255.0
            if img_t.ndimension() == 3:
                img_t = img_t.unsqueeze(0)
            model(img_t)          # gerçek geçiş, CUDA pipeline ısınsın
            print(f'Isınma karesi atlandı ({opt.warmup_frames - warmup_frames}/{opt.warmup_frames})')
            continue

        # ── Tensor hazırlama ─────────────────────────
        img = torch.from_numpy(img).to(device)
        img = img.half() if half else img.float()
        img /= 255.0
        if img.ndimension() == 3:
            img = img.unsqueeze(0)

        # ── Çıkarım ──────────────────────────────────
        t1 = time_synchronized()
        [pred, anchor_grid], seg, ll = model(img)
        t2 = time_synchronized()

        tw1  = time_synchronized()
        pred = split_for_trace_model(pred, anchor_grid)
        tw2  = time_synchronized()

        t3   = time_synchronized()
        pred = non_max_suppression(
            pred, opt.conf_thres, opt.iou_thres,
            classes=opt.classes, agnostic=opt.agnostic_nms
        )
        t4 = time_synchronized()

        # ── Segmentasyon maskeleri ────────────────────
        da_mask = driving_area_mask(seg)   # uint8 0/1
        ll_mask = lane_line_mask(ll)       # uint8 0/1
        blender.update(da_mask, ll_mask)
        serit_durumu = serit_konumu_belirle(ll_mask)

        # ── Her tespit için ───────────────────────────
        for i, det in enumerate(pred):
            p, s, im0, frame_idx = path, '', im0s, getattr(dataset, 'frame', 0)
            p         = Path(p)
            save_path = str(save_dir / p.name)
            txt_path  = str(save_dir / 'labels' / p.stem) + \
                        ('' if dataset.mode == 'image' else f'_{frame_idx}')
            s  += '%gx%g ' % img.shape[2:]
            gn = torch.tensor(im0.shape)[[1, 0, 1, 0]]

            if len(det):
                det[:, :4] = scale_coords(img.shape[2:], det[:, :4], im0.shape).round()

                for *xyxy, conf, cls in reversed(det):
                    if save_txt:
                        xywh = (xyxy2xywh(torch.tensor(xyxy).view(1, 4)) / gn).view(-1).tolist()
                        line = (cls, *xywh, conf) if opt.save_conf else (cls, *xywh)
                        with open(txt_path + '.txt', 'a') as f:
                            f.write(('%g ' * len(line)).rstrip() % line + '\n')

                    if save_img:
                        # Güven skoruna göre kutu kalınlığı: 0.3 → ince, 0.9+ → kalın
                        thickness = max(1, int(conf.item() * 5))
                        plot_one_box(xyxy, im0, line_thickness=thickness)

            print(f'{s}Done. ({t2 - t1:.3f}s)')

            # ── Temporal blending ile görselleştirme ─────
            # Ham segmentasyon çizgilerini yaz (orijinal fonksiyon hâlâ faydalı
            # "base" çizim için, ama renkleri override edeceğiz)
            # show_seg_result'u ATLAMAK daha temiz; blender kendi çizer.
            blended = blender.blend(im0)

            # ── FPS sayacı ────────────────────────────────
            fps_counter += 1
            elapsed = time.time() - fps_last_time
            if elapsed >= 0.5:                           # her yarım saniyede güncelle
                fps_display   = fps_counter / elapsed
                fps_counter   = 0
                fps_last_time = time.time()

            cv2.putText(
                blended,
                f'FPS: {fps_display:.1f}  |  Pencere: {opt.temporal_window} kare',
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA
            )
            if serit_durumu is not None:
                cv2.putText(
                    blended, serit_durumu, (10, 65),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2, cv2.LINE_AA
                )

            # ── Ekrana yaz ───────────────────────────────
            cv2.imshow('YOLOPv2 Temporal (Kapatmak icin Q)', blended)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                cv2.destroyAllWindows()
                return

            # ── Kaydet ───────────────────────────────────
            if save_img:
                if dataset.mode == 'image':
                    cv2.imwrite(save_path, blended)
                else:
                    if vid_path != save_path:
                        vid_path = save_path
                        if isinstance(vid_writer, cv2.VideoWriter):
                            vid_writer.release()
                        if vid_cap:
                            fps_src = vid_cap.get(cv2.CAP_PROP_FPS)
                            fps_src = 30 if fps_src == 0 or fps_src > 100 else fps_src
                            w, h    = blended.shape[1], blended.shape[0]
                        else:
                            fps_src, w, h = 30, blended.shape[1], blended.shape[0]
                            save_path += '.mp4'
                        vid_writer = cv2.VideoWriter(
                            save_path, cv2.VideoWriter_fourcc(*'mp4v'), fps_src, (w, h)
                        )
                    vid_writer.write(blended)

        # ── Zaman istatistikleri ──────────────────────
        inf_time.update(t2 - t1, img.size(0))
        nms_time.update(t4 - t3, img.size(0))
        waste_time.update(tw2 - tw1, img.size(0))

    cv2.destroyAllWindows()
    print('inf : (%.4fs/frame)   nms : (%.4fs/frame)' % (inf_time.avg, nms_time.avg))
    print(f'Done. ({time.time() - t0:.3f}s)')


# ─────────────────────────────────────────────
if __name__ == '__main__':
    opt = make_parser().parse_args()
    print(opt)
    with torch.no_grad():
        detect()
