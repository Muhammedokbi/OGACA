import cv2
import numpy as np

def transform_to_llamas_style(image_path, output_path=None):
    # 1. Resmi Yükle
    img = cv2.imread(image_path)
    if img is None:
        print(f"Hata: {image_path} yüklenemedi.")
        return None
    
    h, w = img.shape[:2]
    
    # 2. RENK AYARI: LLAMAS'ın soğuk, mat ve gri-mavi asfalt tonunu yakalama
    # Resimdeki aşırı sarı sıcaklığı azaltıp saturation'ı (doygunluğu) kısıyoruz
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    h_ch, s_ch, v_ch = cv2.split(hsv)
    
    # Canlı renkleri matlaştır (LLAMAS matlığı için doygunluğu %45 azaltıyoruz)
    s_ch = np.clip(s_ch * 0.55, 0, 255).astype(np.uint8)
    
    # Parlaklığı dengele
    v_ch = np.clip(v_ch * 0.90, 0, 255).astype(np.uint8)
    
    img_matted = cv2.merge((h_ch, s_ch, v_ch))
    img_matted = cv2.cvtColor(img_matted, cv2.COLOR_HSV2BGR)
    
    # Renk dengesini mavi/yeşil tonlara (cool-tone) çekmek için hafif matris manipülasyonu
    # LLAMAS'taki gri-mavi asfalt havasını simüle eder
    img_matted[:, :, 0] = np.clip(img_matted[:, :, 0] * 1.05, 0, 255) # Mavi kanalı artır
    img_matted[:, :, 2] = np.clip(img_matted[:, :, 2] * 0.90, 0, 255) # Kırmızı (sıcaklık) azalt
    
    # 3. KONTRAST (CLAHE): Şerit çizgilerini parlatıp netleştirme
    lab = cv2.cvtColor(img_matted, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    l = clahe.apply(l)
    img_enhanced = cv2.merge((l, a, b))
    img_ready_color = cv2.cvtColor(img_enhanced, cv2.COLOR_LAB2BGR)
    
    # 4. PERSPEKTİF (HOMOGRAPHY): Alçak geniş açıyı, yüksek otoban kamerasına çevirme
    # test0_3.jpg gibi resimlerdeki yayvan şeritleri 1418941784_0846411000_color_rect.jpg gibi dikleştirmek için
    # Giriş yamuk alanı (Pist alanının geometrisi)
    src_pts = np.float32([
        [0, h],              # Sol alt
        [w, h],              # Sağ alt
        [w * 0.62, h * 0.45], # Sağ üst (Ufuk çizgisine yakın)
        [w * 0.38, h * 0.45]  # Sol üst
    ])
    
    # LLAMAS şeritlerinin duruşuna uygun hedef koordinatlar (Tabanı daraltıp yukarı esnetiyoruz)
    dst_pts = np.float32([
        [w * 0.18, h],        # Tabanı içeri çektik (Geniş açıyı daralttık)
        [w * 0.82, h], 
        [w * 0.68, h * 0.42], # Ufuk noktasını yukarı ve içeri konumlandırdık
        [w * 0.32, h * 0.42]
    ])
    
    M = cv2.getPerspectiveTransform(src_pts, dst_pts)
    # Çevre dolgusunu siyah yaparak orijinal LLAMAS 'color_rect' kırpma efektini de simüle ediyoruz
    img_warped = cv2.warpPerspective(img_ready_color, M, (w, h), borderMode=cv2.BORDER_CONSTANT, borderValue=(0,0,0))
    
    # 5. RECTIFICATION EFEKTİ (LLAMAS'ın üst ve altındaki hafif kavisli siyah boşluklar)
    # Modelin üst/alt sınırlardaki yapıya alışması için maskeleme uyguluyoruz
    mask = np.ones((h, w), dtype=np.uint8) * 255
    # Üst ve alttan hafif kavisli kırpma (Opsiyonel ama benzerliği uçurur)
    cv2.ellipse(mask, (w // 2, -int(h*0.05)), (w // 2, int(h*0.1)), 0, 0, 360, 0, -1)
    cv2.ellipse(mask, (w // 2, h + int(h*0.05)), (w // 2, int(h*0.08)), 0, 0, 360, 0, -1)
    img_final = cv2.bitwise_and(img_warped, img_warped, mask=mask)

    if output_path:
        cv2.imwrite(output_path, img_final)
        
    return img_final

# --- TOPLU DÖNÜŞÜMÜ ÇALIŞTIRMA ---
if __name__ == "__main__":
    # Kendi fotoğraflarının listesi
    my_images = ['test0.jpg', 'test1.jpg', 'test2.jpg', 'test3.jpg', 'test4.jpg','test5.jpg','test6.jpg','test17.jpg','test18.jpg','test19.jpg']
    
    for img_name in my_images:
        output_name = f"llamas_style_{img_name}"
        transform_to_llamas_style(img_name, output_name)
        print(f"{img_name} başarıyla LLAMAS formatına dönüştürüldü -> {output_name}")
