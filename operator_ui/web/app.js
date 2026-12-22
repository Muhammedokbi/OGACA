// OGACA araç ekranı: veri akışı ve arayüz durumu.

import { Sahne } from './sahne.js';
import { tabelaCiz, manevraCiz, TABELA_ADLARI } from './tabelalar.js';
import { ikiliAl } from './ikili.js';

const $ = (s) => document.querySelector(s);
const YOKLAMA_MS = 250;

const FIX_ADLARI = { 0: 'Fix yok', 1: 'Fix yok', 2: '2D', 3: '3D', 4: 'DGPS', 5: 'RTK float', 6: 'RTK fixed' };
const KACINMA = {
  NORMAL: ['Normal seyir', 'iyi'],
  COOLDOWN: ['Normal seyir', 'iyi'],
  PLANNING: ['Rota işleniyor', 'uyari'],
  NAVIGATING: ['Kaçınma manevrası', 'uyari'],
  STOPPING: ['Duruluyor · engel', 'tehlike'],
  BLOCKED: ['Engellendi · duruyor', 'tehlike'],
};

const durum = {
  servisler: [],          // [{grup, ad, adimlar}]
  servisDurum: {},
  acikKart: null,
  gunlukAnahtar: null,
  gunlukUretim: -1,
  sonVeri: 0,
  harita: 'gebze',
  rotaMtime: undefined,
  calisan: 0,
  hedefRota: [],          // [[lat, lon]] gps_log.csv
  secim: null,            // haritaya dokunulunca ne yapılacak: 'astar' | 'davranis'
  astar: { noktalar: [], rota: null },
  davranislar: { bekleme: [], aksiyon: [], degisti: false },
  canliYol: null,
  tabelaTur: null,
  lidarSurum: 0,
};
try { durum.harita = localStorage.getItem('ogaca-harita') || 'gebze'; } catch { /* yok */ }

// ------------------------------------------------------------ sahne
// Sahne yalnız bir şey değişince çizilir (telemetri, kamera, katman, pencere boyutu).
// Çizim alanları yalnız çizim anında ölçülür; her karede düzen (layout) okunmaz.
const takipAlani = $('#takipAlani'), haritaAlani = $('#haritaAlani');
const sahne = new Sahne($('#sahne'), () => ({
  takip: takipAlani.getBoundingClientRect(),
  harita: haritaAlani.getBoundingClientRect(),
}));
sahne.aracModeliYukle();
window.ogacaSahne = sahne;   // hata ayıklama için
sahne.onHaritaTik = (lat, lon) => haritaTik(lat, lon);
sahne.onTakipDegisti = (acik) => $('#btnOrtala').dataset.takip = acik ? 'acik' : 'kapali';
$('#btnOrtala').dataset.takip = 'acik';
// Paneller açılıp kapanınca ya da pencere boyutu değişince alanlar değişir: bir kare iste
new ResizeObserver(() => sahne.iste()).observe(takipAlani);
new ResizeObserver(() => sahne.iste()).observe(haritaAlani);

// ------------------------------------------------------------ yardımcılar
async function api(yol, secenek) {
  const yanit = await fetch(yol, { cache: 'no-store', ...secenek });
  let veri = null;
  try { veri = await yanit.json(); } catch { /* boş gövde */ }
  if (!yanit.ok) {
    const hata = new Error(veri?.hata || `${yanit.status} ${yanit.statusText}`);
    hata.kod = yanit.status;
    hata.veri = veri;
    throw hata;
  }
  return veri;
}

function post(yol, govde = {}) {
  return api(yol, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(govde) });
}

let bildirimZaman;
function bildir(metin, tur = 'bilgi') {
  const el = $('#bildirim');
  el.textContent = metin;
  el.dataset.tur = tur;
  el.hidden = false;
  clearTimeout(bildirimZaman);
  bildirimZaman = setTimeout(() => { el.hidden = true; }, 3600);
}

function yaz(sec, metin, renk) {
  const el = typeof sec === 'string' ? $(sec) : sec;
  if (el.textContent !== metin) el.textContent = metin;
  veri(el, 'renk', renk);
}

// DOM'a yalnız değer değişince yaz: her yoklamada (4 Hz) aynı değeri yeniden yazmak
// tarayıcıya stil ve düzen (layout) hesabını boşuna yaptırır.
function ozellik(el, ad, deger) { if (el[ad] !== deger) el[ad] = deger; }
function veri(el, ad, deger) {
  if (deger === undefined || deger === null) { if (ad in el.dataset) delete el.dataset[ad]; }
  else if (el.dataset[ad] !== String(deger)) el.dataset[ad] = deger;
}
function nitelik(el, ad, deger) { if (el.getAttribute(ad) !== deger) el.setAttribute(ad, deger); }

function mesafe(m) {
  if (m == null || !Number.isFinite(m)) return '–';
  return m >= 1000 ? `${(m / 1000).toFixed(2)} km` : `${Math.round(m)} m`;
}

function sureMetni(sn) {
  if (sn == null || !Number.isFinite(sn)) return '–';
  sn = Math.round(sn);
  if (sn < 60) return `${sn} sn`;
  const dk = Math.floor(sn / 60);
  if (dk < 60) return `${dk} dk ${String(sn % 60).padStart(2, '0')} sn`;
  return `${Math.floor(dk / 60)} sa ${dk % 60} dk`;
}

function hzRenk(hz, iyi) {
  if (hz == null) return 'soluk';
  if (hz >= iyi) return 'iyi';
  return hz > 0 ? 'uyari' : 'tehlike';
}

// ------------------------------------------------------------ saat
function saatTazele() {
  const t = new Date();
  $('#saat').textContent = t.toLocaleTimeString('tr-TR', { hour: '2-digit', minute: '2-digit' });
}
saatTazele();
setInterval(saatTazele, 5000);

// ------------------------------------------------------------ telemetri
function telemetriGoster(v) {
  const t = v.telemetri || {};
  const bos = !t || Object.keys(t).length === 0;

  const sim = v.mod === 'sim';
  durum.mod = v.mod;
  ozellik($('#demoRozet'), 'hidden', !(v.demo || sim));
  yaz('#demoRozet', sim ? 'SİMÜLASYON' : 'DEMO');
  $('#demoRozet').title = sim ? (v.sim_durum || 'Gazebo simülasyonu') : 'Telemetri benzetimdir; hiçbir süreç başlatılmaz';

  // Köprü
  const kopru = $('#kopru');
  if (v.ros_yok) {
    veri(kopru, 'durum', 'tehlike');
    yaz('#kopruMetin', 'ROS 2 yok');
    kopru.title = 'Bu bilgisayarda ROS 2 Jazzy yok; ekran araç bilgisayarında çalışmalı.';
  } else if (v.kopru?.hata) {
    veri(kopru, 'durum', 'tehlike');
    yaz('#kopruMetin', 'Köprü hatası');
    ozellik(kopru, 'title', v.kopru.hata);
  } else if (v.kopru?.bagli) {
    veri(kopru, 'durum', 'iyi');
    yaz('#kopruMetin', sim ? 'Gazebo bağlı' : (v.demo ? 'Benzetim' : 'ROS bağlı'));
    ozellik(kopru, 'title', '');
  } else {
    veri(kopru, 'durum', sim && /^Hata/.test(v.sim_durum || '') ? 'tehlike' : 'uyari');
    yaz('#kopruMetin', sim ? (v.sim_durum || 'Bağlanıyor') : (v.mod ? 'Bağlanıyor' : 'Mod seçin'));
    ozellik(kopru, 'title', sim ? 'Gazebo simülasyonu' : 'ros_kopru.py veri göndermiyor');
  }

  ozellik($('#parkHedef'), 'hidden', false);

  // Viraj: araç virajda ya da virajdan 10 m önceyse işaretle (virajda ZED engel gözlemcisi kapatılır)
  const vj = v.viraj;
  const virajRozet = $('#virajRozet');
  if (vj && vj.durum !== 'yok') {
    ozellik(virajRozet, 'textContent', vj.durum === 'virajda' ? 'VİRAJ' : `VİRAJ ${Math.round(vj.mesafe ?? 0)} m`);
    ozellik(virajRozet, 'title', 'Hedef rotadaki viraj: virajda engel algılama davranışla kapatılır (Rota → Davranışlar)');
    ozellik(virajRozet, 'hidden', false);
  } else {
    ozellik(virajRozet, 'hidden', true);
  }
  // ZED engel algısı açık mı kapalı mı (davranışlara ve virajlara göre; viraj başında kapanır, sonunda açılır)
  const zedRozet = $('#zedRozet');
  if (vj) {
    const kapali = !!vj.zed_kapali;
    ozellik(zedRozet, 'hidden', false);
    veri(zedRozet, 'durum', kapali ? 'kapali' : 'acik');
    ozellik(zedRozet, 'textContent', kapali ? 'ZED KAPALI' : 'ZED AÇIK');
    zedRozet.title = kapali
      ? (vj.zed_varsayilan_kapali
        ? 'ZED engel algısı varsayılan KAPALI (araçta OGACA_ENGEL_KAPALI=1); açmak için OGACA_ENGEL_KAPALI=0 verin'
        : 'ZED engel algısı şu an kapalı: virajda engel gelmez, virajdan önce kapatılır')
      : 'ZED engel algısı açık: 1.5 m içindeki engelde araç durur; virajlarda otomatik kapanır';
  } else {
    ozellik(zedRozet, 'hidden', true);
  }
  // LiDAR açık mı kapalı mı (davranışlara göre: virajda ve park alanında kapalı)
  const lidarRozet = $('#lidarRozet');
  if (vj) {
    const lk = !!vj.lidar_kapali;
    ozellik(lidarRozet, 'hidden', false);
    veri(lidarRozet, 'durum', lk ? 'kapali' : 'acik');
    ozellik(lidarRozet, 'textContent', lk ? 'LiDAR KAPALI' : 'LiDAR AÇIK');
    lidarRozet.title = lk
      ? 'LiDAR şu an kapalı: virajda ya da park alanında (rota davranışlarına göre)'
      : 'LiDAR açık; virajlarda ve park alanına girişte kapanır';
  } else {
    ozellik(lidarRozet, 'hidden', true);
  }

  // Hedef rota dosyası değiştiyse (park hedefi değişti) yeniden yükle
  if (durum.rotaMtime !== undefined && v.rota_mtime !== durum.rotaMtime) {
    const h = encodeURIComponent(durum.harita), m = sahne.merkez;
    Promise.all([
      api(`/api/parkur?harita=${h}`),
      ikiliAl(`/api/parkur-geo?harita=${h}&lat=${m.lat}&lon=${m.lon}`),
    ])
      .then(([p, geo]) => {
        sahne.parkurYukle(geo, { sadeceRota: true });
        durum.hedefRota = p.hedef_rota;
        virajlariIsaretle(p.virajlar);
        setTimeout(virajDavranislariniTazele, 1200);
      })
      .catch(() => {});
  }
  durum.rotaMtime = v.rota_mtime;

  // Hız
  const hiz = t.hiz;
  yaz('#hizSayi', hiz == null ? '–' : String(Math.round(hiz * 3.6)));
  yaz('#hizAlt', hiz == null ? ' ' : `${hiz.toFixed(2)} m/s`);

  // Sürüş modu (/ogaca)
  const og = t.ogaca;
  const mod = $('#mod');
  if (og) {
    const aktif = og.durum === 'ACTIVE';
    veri(mod, 'durum', aktif ? 'aktif' : 'uyari');
    yaz('#modMetin', `${aktif ? 'Otonom' : og.durum} · ${og.yon}`);
  } else {
    veri(mod, 'durum', bos ? '' : 'uyari');
    yaz('#modMetin', bos ? 'Veri yok' : 'Nav2 komutu yok');
  }
  if (t.kacinma === 'BLOCKED' || t.kacinma === 'STOPPING') mod.dataset.durum = 'tehlike';

  // GPS
  const gps = $('#gpsCip');
  if (bos) {
    veri(gps, 'durum', 'yok');
    yaz('#gpsMetin', 'GPS yok');
  } else {
    let metin = FIX_ADLARI[t.fix_type] ?? (t.fix_type == null ? 'GPS' : String(t.fix_type));
    if (t.uydu != null) metin += ` · ${t.uydu} uydu`;
    if (t.sigma != null) metin += ` · ±${t.sigma.toFixed(2)} m`;
    veri(gps, 'durum', t.fix_var ? (t.fix_type >= 5 ? 'iyi' : 'uyari') : 'yok');
    yaz('#gpsMetin', metin);
  }

  // Direksiyon
  const aci = og?.aci;
  if (aci == null) {
    yaz('#direksiyonAci', '–');
    yaz('#direksiyonYon', 'direksiyon');
    nitelik($('#direksiyonYay'), 'd', 'M60 8 A50 50 0 0 1 60 8');
  } else {
    yaz('#direksiyonAci', `${Math.abs(aci).toFixed(1)}°`, og.gecerli ? undefined : 'tehlike');
    yaz('#direksiyonYon', og.gecerli ? (og.direksiyon || 'direksiyon').toLowerCase() : 'ackermann geçersiz');
    // OgacaCommand: pozitif açı = SOL. Yay tepe noktasından sapar; ±35° tam yay
    const oran = Math.max(-1, Math.min(1, -aci / 35));
    const bitis = (90 - oran * 90) * Math.PI / 180;
    const x = 60 + 50 * Math.cos(bitis), y = 58 - 50 * Math.sin(bitis);
    nitelik($('#direksiyonYay'), 'd', `M60 8 A50 50 0 0 ${oran >= 0 ? 1 : 0} ${x.toFixed(1)} ${y.toFixed(1)}`);
  }

  // Ölçümler
  const k = KACINMA[t.kacinma];
  yaz('#kacinma', k ? k[0] : (bos ? '–' : (t.kacinma || 'Supervizör yok')), k ? k[1] : 'soluk');
  yaz('#imuHz', t.imu_hz == null ? '–' : `${Math.round(t.imu_hz)} Hz`, hzRenk(t.imu_hz, 80));
  yaz('#lioHz', t.lio_hz == null ? '–' : `${t.lio_hz.toFixed(1)} Hz`, hzRenk(t.lio_hz, 5));
  tabelaGoster(v.tabela, v.tabela_gecmisi);

  // Konum yok: araç rota başında park hâlinde gösterilir
  const konumVar = t.lat != null && t.lon != null;
  ozellik($('#konumYok'), 'hidden', konumVar);
  if (!konumVar) {
    yaz('#konumYokNeden', v.ros_yok
      ? 'bu bilgisayarda ROS 2 yok'
      : bos ? 'telemetri yok · uçuş kontrolcüsünü başlatın' : 'GPS fix bekleniyor');
  }

  sahne.telemetri(t);
  if (v.lidar_surum !== durum.lidarSurum) lidarTazele(v.lidar_surum);
  sahne.zedDurumu(v.zed_engel, !!v.viraj?.zed_kapali);
  // Nav2 çalışıyorsa kaçınma çizgisi hep çizilir (denetçi henüz durum yollamadıysa "normal" sayılır)
  const nav2Acik = v.servisler?.nav2?.durum === 'calisiyor';
  sahne.lidarKacinmaDurumu(t.kacinma ?? (nav2Acik ? 'NORMAL' : null), !!v.viraj?.lidar_kapali);
  canliRotaGoster(v.canli_rota);

  // Rota kartı: kalan / sapma sunucuda (Rust, rota::canli_rota) hesaplanır
  const cr = v.canli_rota;
  const toplam = cr?.toplam || sahne.rotaToplam();
  yaz('#rotaToplam', toplam ? mesafe(toplam) : '–');
  if (konumVar && cr && cr.mod !== 'yok' && toplam) {
    yaz('#rotaKalan', mesafe(cr.kalan));
    yaz('#rotaSure', hiz > 0.2 ? sureMetni(cr.kalan / hiz) : '–');
    ozellik($('#rotaIlerleme').style, 'width', `${Math.max(0, Math.min(100, 100 * (1 - cr.kalan / toplam)))}%`);
    yaz('#rotaAlt', cr.sapma > 5
      ? `Rotadan ${cr.sapma.toFixed(0)} m uzakta`
      : `${t.lat.toFixed(6)}, ${t.lon.toFixed(6)}`);
  } else if (toplam) {
    yaz('#rotaKalan', '–');
    yaz('#rotaSure', '–');
    ozellik($('#rotaIlerleme').style, 'width', '0%');
    yaz('#rotaAlt', 'Konum bekleniyor');
  }

  // Asistan
  const llm = $('#llmYorum');
  if (v.llm) {
    if (llm.dataset.metin !== v.llm) {     // yalnız yorum değişince yeniden kur
      llm.innerHTML = '';
      const b = document.createElement('strong'); b.textContent = 'Son yorum';
      const s = document.createElement('span'); s.textContent = v.llm;
      s.style.color = 'var(--yazi)';
      llm.append(b, s);
      veri(llm, 'metin', v.llm);
      veri(llm, 'dolu', '1');
    }
  } else if (llm.dataset.dolu) {
    llm.innerHTML = '<strong>LLM yorumcu kapalı</strong><span>Servisler kartından “LLM-Ogaca yorumcu”yu başlatınca son yorum burada görünür.</span>';
    delete llm.dataset.dolu;
    delete llm.dataset.metin;
  }

  // Kameralar: hangi kamera canlı (kareleri aşağıdaki kameraDongusu çeker)
  durum.kameralar = v.kameralar || {};
  if (durum.acikKart === 'kameralar') {
    for (const fig of document.querySelectorAll('.kamera')) {
      const canli = !!durum.kameralar[fig.dataset.kamera];
      if (!canli) {
        ozellik(fig.querySelector('img'), 'hidden', true);
        fig.querySelector('img').removeAttribute('src');
        ozellik(fig.querySelector('span'), 'hidden', false);
      }
    }
  }

  // Servis durumları
  durum.servisDurum = v.servisler || {};
  servisDurumlariniCiz();
  yaz('#siraliDurum', v.sirali || '');
}

// LiDAR ve Nav2 engel noktaları: sunucu köprü satırını bir kez ikiliye çevirir; burada
// yalnız sürüm değişince (≈2 Hz) indirilir. Aynı anda tek istek; arada sürüm ilerlerse tekrar.
let lidarIstek = null;
async function lidarTazele(surum) {
  durum.lidarSurum = surum;
  if (lidarIstek) return;
  lidarIstek = (async () => {
    try {
      const { blok } = await ikiliAl('/api/lidar');
      sahne.lidarAyarla(blok('lidar'), blok('lidar_renk'), blok('engel'));
    } catch { /* sonraki sürümde tekrar */ }
  })();
  await lidarIstek;
  lidarIstek = null;
}

let yoklamaHata = 0;
async function yokla() {
  try {
    const v = await api('/api/durum');
    yoklamaHata = 0;
    durum.sonVeri = Date.now();
    telemetriGoster(v);
  } catch {
    yoklamaHata++;
    if (yoklamaHata === 3) {
      $('#kopru').dataset.durum = 'tehlike';
      yaz('#kopruMetin', 'Sunucu yanıt vermiyor');
    }
  } finally {
    setTimeout(yokla, yoklamaHata > 3 ? 2000 : YOKLAMA_MS);
  }
}

// ------------------------------------------------------------ servisler
function servisListesiCiz() {
  const kap = $('#servisListesi');
  kap.innerHTML = '';
  const secim = $('#gunlukSecim');
  secim.innerHTML = '<option value="arayuz">Araç olayları</option>';
  for (const grup of durum.servisler) {
    const g = document.createElement('div');
    g.className = 'servis-grup';
    const h = document.createElement('h3');
    h.textContent = grup.ad;
    g.append(h);
    const og = document.createElement('optgroup');
    og.label = grup.ad;
    for (const a of grup.adimlar) {
      const satir = document.createElement('div');
      satir.className = 'servis';
      satir.dataset.anahtar = a.anahtar;
      satir.innerHTML = `
        <span class="servis-nokta" aria-hidden="true"></span>
        <div class="servis-metin">
          <div class="servis-ad"></div>
          <div class="servis-aciklama"></div>
        </div>
        <span class="servis-sure"></span>
        <div class="servis-eylem" style="display:flex;gap:4px;align-items:center">
          <button class="servis-gunluk" type="button">Günlük</button>
          <button class="btn" type="button" data-islem>Başlat</button>
        </div>`;
      satir.querySelector('.servis-ad').textContent = a.ad;
      const ac = satir.querySelector('.servis-aciklama');
      ac.textContent = a.aciklama || a.komut;
      if (a.not) {
        const n = document.createElement('div');
        n.className = 'servis-not';
        n.textContent = a.not;
        ac.after(n);
      }
      satir.querySelector('.servis-gunluk').addEventListener('click', () => gunlukAc(a.anahtar));
      satir.querySelector('[data-islem]').addEventListener('click', (e) => servisTikla(a, e.currentTarget));
      g.append(satir);

      const o = document.createElement('option');
      o.value = a.anahtar;
      o.textContent = a.ad;
      og.append(o);
    }
    kap.append(g);
    secim.append(og);
  }
  servisDurumlariniCiz();
}

function parkDugmeleriCiz(sayi) {
  const kap = $('#parkDugmeler');
  kap.innerHTML = '';
  for (let i = 1; i <= sayi; i++) {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = String(i);
    b.setAttribute('aria-label', `Park hedefi ${i}`);
    b.addEventListener('click', async () => {
      try {
        await post('/api/hedef', { rakam: i });
        bildir(`Park hedefi ${i} istendi; sonuç Günlük › Araç olayları’nda`);
      } catch (e) {
        bildir(`Park hedefi: ${e.message}`, 'hata');
      }
    });
    kap.append(b);
  }
}

function servisDurumlariniCiz() {
  let calisan = 0;
  for (const satir of document.querySelectorAll('.servis')) {
    const d = durum.servisDurum[satir.dataset.anahtar] || { durum: 'kapali' };
    if (d.durum === 'calisiyor') calisan++;
    if (satir.dataset.durum !== d.durum) {
      veri(satir, 'durum', d.durum);
      const btn = satir.querySelector('[data-islem]');
      if (!btn.dataset.bekliyor) {
        ozellik(btn, 'textContent', d.durum === 'calisiyor' ? 'Durdur' : 'Başlat');
        btn.className = d.durum === 'calisiyor' ? 'btn btn-durdur' : 'btn';
      }
    }
    const hazirlaniyor = d.durum === 'calisiyor' && d.hazir === false;
    veri(satir, 'hazirlaniyor', hazirlaniyor ? '1' : '');
    yaz(satir.querySelector('.servis-sure'),
      hazirlaniyor ? 'Hazırlanıyor…' : d.durum === 'calisiyor' ? sureMetni(d.sure) : d.durum === 'hata' ? `çıkış ${d.kod}` : '');
  }
  durum.calisan = calisan;
  ozellik($('#otonomDugmeler'), 'hidden', durum.servisDurum.gps?.durum !== 'calisiyor');
  const rozet = $('#calisanSayi');
  ozellik(rozet, 'hidden', calisan === 0);
  ozellik(rozet, 'textContent', String(calisan));
}

function onayIste(metin, { baslik = 'Onay gerekli', eylem = 'Onayla' } = {}) {
  const pencere = $('#onayPenceresi');
  $('#onayBaslik').textContent = baslik;
  $('#onayEvet').textContent = eylem;
  $('#onayMetin').textContent = metin;
  pencere.returnValue = '';
  return new Promise((coz) => {
    pencere.addEventListener('close', () => coz(pencere.returnValue === 'evet'), { once: true });
    pencere.showModal();
    pencere.querySelector('[value="iptal"]').focus();
  });
}

async function servisTikla(adim, btn) {
  const calisiyor = durum.servisDurum[adim.anahtar]?.durum === 'calisiyor';
  btn.dataset.bekliyor = '1';
  btn.disabled = true;
  btn.textContent = calisiyor ? 'Durduruluyor' : 'Başlatılıyor';
  try {
    if (calisiyor) {
      await post(`/api/servis/${adim.anahtar}/durdur`);
    } else {
      let onay = false;
      if (adim.uyari) {
        onay = await onayIste(adim.uyari, { baslik: adim.ad, eylem: 'Başlat' });
        if (!onay) return;
      }
      await post(`/api/servis/${adim.anahtar}/baslat`, { onay });
      bildir(`${adim.ad} başlatıldı`);
    }
  } catch (e) {
    bildir(`${adim.ad}: ${e.message}`, 'hata');
  } finally {
    delete btn.dataset.bekliyor;
    btn.disabled = false;
    const sat = btn.closest('.servis');
    if (sat) delete sat.dataset.durum;   // bir sonraki yoklamada yeniden çizilsin
    servisDurumlariniCiz();
  }
}

$('#btnSirali').addEventListener('click', async () => {
  try {
    const v = await post('/api/sirayla-baslat');
    bildir(v.tamam ? 'Sıralı başlatma başladı: LiDAR → Nav2 → GLIM' : 'Sıralı başlatma zaten sürüyor');
  } catch (e) {
    bildir(`Sıralı başlatma: ${e.message}`, 'hata');
  }
});

$('#btnHepsiniDurdur').addEventListener('click', async () => {
  try {
    await post('/api/hepsini-durdur');
    bildir('Tüm servislere durdurma sinyali gönderildi');
  } catch (e) {
    bildir(`Durdurulamadı: ${e.message}`, 'hata');
  }
});

// Otonom sürüş: GPS rota takibi servisi açıkken başlat/bitir
$('#btnOtonomSur').addEventListener('click', async () => {
  const nav2 = durum.servisDurum.nav2;
  const nav2Uyari = nav2?.durum === 'calisiyor' && nav2.hazir === false
    ? '\n\nUYARI: Nav2 henüz hazır değil (Hazırlanıyor…). Hazır olmadan engelden kaçış rotası çizilmez; araç yalnız ZED ile durur.'
    : '';
  const tamam = await onayIste(
    'Araç hedef rotayı izleyerek HAREKET EDECEK. Çevrenin boş olduğundan, aracın OTONOM modda ve acil durdurmanın erişilebilir olduğundan emin olun.' + nav2Uyari,
    { baslik: 'Otonom sürüşü başlat', eylem: 'Sürüşe başla' });
  if (!tamam) return;
  try {
    await post('/api/otonom/basla');
    bildir('Otonom sürüş komutu verildi');
  } catch (e) {
    bildir(e.message, 'hata');
  }
});
$('#btnOtonomBitir').addEventListener('click', async () => {
  try {
    await post('/api/otonom/dur');
    bildir('Sürüş bitiriliyor; araç durur');
  } catch (e) {
    bildir(e.message, 'hata');
  }
});

// Asistan: yazılı komut → güvenli eylem (hareket ettirenler onay ister)
$('#asistanForm').addEventListener('submit', async (e) => {
  e.preventDefault();
  const metin = $('#asistanMetin').value.trim();
  if (!metin) return;
  try {
    let v = await post('/api/asistan', { metin });
    if (v.onay_gerekli) {
      const tamam = await onayIste(v.yanit, { baslik: 'Asistan komutu', eylem: 'Uygula' });
      if (!tamam) { yaz('#asistanYanit', 'Vazgeçildi.'); return; }
      v = await post('/api/asistan', { metin, onay: true });
    }
    yaz('#asistanYanit', v.yanit, v.anlasildi === false || v.tamam === false ? 'tehlike' : 'iyi');
    if (v.tamam) $('#asistanMetin').value = '';
  } catch (err) {
    yaz('#asistanYanit', err.message, 'tehlike');
  }
});

// ------------------------------------------------------------ günlük
function gunlukAc(anahtar) {
  durum.gunlukAnahtar = anahtar;
  durum.gunlukUretim = -1;
  $('#gunlukSecim').value = anahtar;
  kartAc('gunluk');
  gunlukTazele();
}

$('#gunlukSecim').addEventListener('change', (e) => gunlukAc(e.target.value));

async function gunlukTazele() {
  if (durum.acikKart !== 'gunluk') return;
  const anahtar = durum.gunlukAnahtar || $('#gunlukSecim').value;
  if (!anahtar) return;
  durum.gunlukAnahtar = anahtar;
  try {
    const v = await api(`/api/log?anahtar=${encodeURIComponent(anahtar)}&son=400`);
    if (v.uretim === durum.gunlukUretim) return;
    durum.gunlukUretim = v.uretim;
    const konsol = $('#konsol');
    konsol.textContent = v.satirlar.length ? v.satirlar.join('\n') : 'Bu servis henüz çıktı üretmedi.';
    if ($('#gunlukTakip').checked) konsol.scrollTop = konsol.scrollHeight;
  } catch (e) {
    $('#konsol').textContent = `Günlük okunamadı: ${e.message}`;
  }
}
setInterval(gunlukTazele, 700);

// ------------------------------------------------------------ kartlar
function kartlariGenislet() {
  for (const k of document.querySelectorAll('.kart')) k.removeAttribute('data-daralmis');
  for (const b of document.querySelectorAll('.daralt')) { b.textContent = '⌄'; b.setAttribute('aria-label', 'Paneli gizle'); }
}

function kartAc(ad) {
  const ayni = durum.acikKart === ad;
  kartlariGenislet();
  if (ayni && ad === 'rota' && durum.astar.noktalar.length) {
    bildir('Çizilen rota haritada duruyor; kaydetmek veya silmek için Rota panelini açın.');
  }
  durum.acikKart = ayni ? null : ad;
  for (const k of document.querySelectorAll('.kart')) k.hidden = k.dataset.kart !== durum.acikKart;
  $('#kartKatmani').hidden = !durum.acikKart;
  for (const b of document.querySelectorAll('.dok-btn[data-ac]')) {
    b.setAttribute('aria-pressed', String(b.dataset.ac === durum.acikKart));
  }
  if (durum.acikKart === 'gunluk') {
    if (!durum.gunlukAnahtar) durum.gunlukAnahtar = $('#gunlukSecim').value;
    durum.gunlukUretim = -1;
    gunlukTazele();
  }
  rotaKartiDurumu();
  if (durum.acikKart === 'ayarlar') ayarlariYukle();
  sahne.iste();
}

for (const b of document.querySelectorAll('.dok-btn[data-ac]')) {
  b.addEventListener('click', () => kartAc(b.dataset.ac));
}
for (const b of document.querySelectorAll('[data-kapat]')) {
  b.addEventListener('click', () => kartAc(durum.acikKart));
}
document.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && durum.acikKart && !$('#onayPenceresi').open) kartAc(durum.acikKart);
});

// ------------------------------------------------------------ harita düğmeleri
$('#btnBoyut').addEventListener('click', (e) => {
  const uc = e.currentTarget.getAttribute('aria-pressed') !== 'true';
  e.currentTarget.setAttribute('aria-pressed', String(uc));
  e.currentTarget.textContent = uc ? '3D' : '2D';
  sahne.boyutAyarla(uc);
});
$('#btnOrtala').addEventListener('click', () => sahne.ortala());
$('#btnYakin').addEventListener('click', () => sahne.yakinlastir(0.7));
$('#btnUzak').addEventListener('click', () => sahne.yakinlastir(1.4));

// ------------------------------------------------------------ tema
function temaMetni() {
  const t = sahne.temaAdi;
  $('#temaMetin').textContent = t === 'acik' ? 'Açık' : 'Koyu';
}
$('#btnTema').addEventListener('click', () => {
  const yeni = sahne.temaAdi === 'acik' ? 'koyu' : 'acik';
  document.documentElement.dataset.tema = yeni;
  try { localStorage.setItem('ogaca-tema', yeni); } catch { /* gizli pencere */ }
  sahne.temaUygula();
  temaMetni();
});
window.matchMedia('(prefers-color-scheme: light)').addEventListener('change', () => {
  sahne.temaUygula();
  temaMetni();
});
temaMetni();

// ------------------------------------------------------------ harita seçimi
async function haritaYukle(anahtar) {
  durum.harita = anahtar;
  try { localStorage.setItem('ogaca-harita', anahtar); } catch { /* yok */ }
  for (const b of document.querySelectorAll('#haritaSecim button')) {
    b.setAttribute('aria-checked', String(b.dataset.harita === anahtar));
  }
  try {
    const h = encodeURIComponent(anahtar);
    const [p, geo] = await Promise.all([api(`/api/parkur?harita=${h}`), ikiliAl(`/api/parkur-geo?harita=${h}`)]);
    sahne.parkurYukle(geo);
    durum.hedefRota = p.hedef_rota;
    virajlariIsaretle(p.virajlar);
    virajDavranislariniTazele();
    davranisPinleri();
    const baslik = p.anahtar === 'gebze' ? 'Gebze parkuru'
      : p.anahtar === 'kayit' ? 'Kayıtlı rota' : p.ad.charAt(0) + p.ad.slice(1).toLocaleLowerCase('tr');
    yaz('#rotaBaslik', baslik);
    if (!p.kenar_sayisi) {
      yaz('#rotaAlt', 'Bu harita için dosya yok');
    } else {
      yaz('#rotaAlt', p.hedef_rota.length ? 'Hedef rota: gps_log.csv' : 'Hedef rota yok (gps_log.csv boş)');
    }
  } catch (e) {
    bildir(`Harita yüklenemedi: ${e.message}`, 'hata');
  }
}

// Servis çalışırken pencere kapatılırsa uyar (kapanınca servisler durur)
window.addEventListener('beforeunload', (e) => {
  if (durum.calisan > 0) { e.preventDefault(); e.returnValue = ''; }
});

// ------------------------------------------------------------ açılış
(async function ac() {
  try {
    const [haritalar, servisler] = await Promise.all([api('/api/haritalar'), api('/api/servisler')]);
    const kap = $('#haritaSecim');
    for (const h of haritalar.haritalar) {
      const b = document.createElement('button');
      b.type = 'button';
      b.setAttribute('role', 'radio');
      b.dataset.harita = h.anahtar;
      b.textContent = h.ad;
      b.addEventListener('click', () => haritaYukle(h.anahtar));
      kap.append(b);
    }
    if (!haritalar.haritalar.some((h) => h.anahtar === durum.harita)) durum.harita = 'gebze';
    durum.servisler = servisler.gruplar;
    servisListesiCiz();
    parkDugmeleriCiz(servisler.park_sayisi || 0);
    durum.gunlukAnahtar = 'arayuz';
    await haritaYukle(durum.harita);
    api('/api/ayarlar').then(sahneyeUygula).catch(() => {});
  } catch (e) {
    bildir(`Açılış verisi alınamadı: ${e.message}`, 'hata');
  }
  yokla();
})();

// ------------------------------------------------------------ tabela
function tabelaGoster(tabela, gecmis) {
  const kutu = $('#tabelaGosterge');
  const tur = tabela?.tur ?? null;
  if (!tabela) {
    kutu.hidden = true;
    sahne.tabelaGoster(null);
  } else {
    kutu.hidden = false;
    kutu.dataset.eski = tabela.yas > 10 ? '1' : '0';
    if (tur !== durum.tabelaTur) {
      const c = $('#tabelaTuval').getContext('2d');
      if (!tur || !tabelaCiz(c, tur, 112)) {
        tabelaCiz(c, 'engel', 112);
      }
      durum.tabelaTur = tur;
    }
    yaz('#tabelaAd', tur ? TABELA_ADLARI[tur] : tabela.metin.split(' - ')[0]);
    const parca = [];
    if (tabela.mesafe != null) parca.push(`${tabela.mesafe.toFixed(1)} m`);
    if (tabela.asama) parca.push(tabela.asama);
    yaz('#tabelaDetay', parca.join(' · '));
    // 3D sahnede yalnızca taze tabela gösterilir
    sahne.tabelaGoster(tabela.yas <= 10 ? tur : null, tabela.mesafe);
  }

  const liste = $('#tabelaGecmisi');
  const anahtar = (gecmis || []).map((g) => `${g.zaman}|${g.metin}`).join('\n');
  if (liste.dataset.anahtar === anahtar) return;
  liste.dataset.anahtar = anahtar;
  liste.innerHTML = '';
  if (!gecmis?.length) {
    liste.innerHTML = '<li class="bos-satir">Henüz tabela algılanmadı.</li>';
    return;
  }
  for (const g of gecmis) {
    const li = document.createElement('li');
    const c = document.createElement('canvas');
    c.width = c.height = 56;
    if (!g.tur || !tabelaCiz(c.getContext('2d'), g.tur, 56)) tabelaCiz(c.getContext('2d'), 'engel', 56);
    const ad = document.createElement('span');
    ad.textContent = g.metin;
    const zaman = document.createElement('time');
    zaman.textContent = new Date(g.zaman * 1000).toLocaleTimeString('tr-TR', { hour: '2-digit', minute: '2-digit', second: '2-digit' });
    li.append(c, ad, zaman);
    liste.append(li);
  }
}

// ------------------------------------------------------------ anlık rotalama
const MANEVRA_METNI = {
  saga: 'Sağa dönün',
  sola: 'Sola dönün',
  duz: 'Düz devam edin',
  varis: 'Varış noktası',
  geri_don: 'Geri dönün',
};

function canliRotaGoster(cr) {
  const yeniden = cr?.mod === 'yeniden';
  sahne.rotaKatmani('canli', yeniden ? cr.yol : null, 0x22c3ee, 1.1, 0.1);
  durum.canliYol = yeniden ? cr.yol : null;
  ozellik($('#yeniRota'), 'hidden', !yeniden);
  ozellik($('#lejantCanli'), 'hidden', !yeniden);
  if (yeniden) yaz('#yeniRotaMetin', `Rotadan ${cr.sapma.toFixed(0)} m çıkıldı · A* ile yeni rota`);

  const m = cr?.manevra;
  const kutu = $('#manevra');
  ozellik(kutu, 'hidden', !m);
  if (!m) return;
  if (kutu.dataset.tur !== m.tur) {
    manevraCiz($('#manevraOk').getContext('2d'), m.tur, 112, '#ffffff');
    veri(kutu, 'tur', m.tur);
  }
  yaz('#manevraMesafe', m.tur === 'duz' && m.mesafe >= 250 ? '250+ m' : mesafe(m.mesafe));
  yaz('#manevraAciklama', MANEVRA_METNI[m.tur] || m.tur);
}

$('#btnYeniRotaKaydet').addEventListener('click', async () => {
  const yol = durum.canliYol;
  if (!yol) return;
  const tamam = await onayIste(
    `Yeni rota (${yol.length} nokta) navigation/gps_log.csv dosyasına hedef rota olarak yazılsın mı? GPS rota takibi çalışıyorsa yeni rotayı hemen kullanır.`,
    { baslik: 'Yeni rotayı kaydet', eylem: 'Kaydet' });
  if (!tamam) return;
  try {
    await post('/api/rota/kaydet', { rota: yol });
    bildir('Yeni rota hedef rota olarak kaydedildi');
  } catch (e) {
    bildir(`Kaydedilemedi: ${e.message}`, 'hata');
  }
});

// ------------------------------------------------------------ rota kartı (A* ve davranışlar)
const DAVRANIS = {
  bekle: { ad: 'Bekle', renk: '#8b5cf6' },
  engel_kapat: { ad: 'Engel algılama kapalı', renk: '#ef4444' },
  engel_ac: { ad: 'Engel algılama açık', renk: '#22a35a' },
  lidar_kapat: { ad: 'LiDAR kapalı', renk: '#f59e0b' },
  lidar_ac: { ad: 'LiDAR açık', renk: '#0891b2' },
  geri_vites: { ad: 'Geri vites', renk: '#db2777' },
  ileri_vites: { ad: 'İleri vites', renk: '#2563eb' },
};
let rotaSekme = 'astar';
let yolAgiCizgileri = null;

for (const b of document.querySelectorAll('[data-sekme]')) {
  b.addEventListener('click', () => {
    rotaSekme = b.dataset.sekme;
    for (const x of document.querySelectorAll('[data-sekme]')) x.setAttribute('aria-selected', String(x === b));
    for (const x of document.querySelectorAll('[data-sekme-icerik]')) x.hidden = x.dataset.sekmeIcerik !== rotaSekme;
    rotaKartiDurumu();
  });
}

async function rotaKartiDurumu() {
  const acik = durum.acikKart === 'rota';
  const astar = acik && rotaSekme === 'astar';
  durum.secim = astar ? 'astar' : (durum.secim === 'davranis' && acik ? 'davranis' : null);
  if (astar) {
    if (!yolAgiCizgileri) {
      yaz('#astarIpucu', 'Yol ağı hazırlanıyor…');
      try {
        yolAgiCizgileri = (await api('/api/yol-agi')).cizgiler;
        yaz('#astarIpucu', 'Başlangıç aracın bulunduğu yer. Haritada gitmek istediğiniz yere dokunun; rota A* ile hemen çizilir. Araya uğramak istediğiniz yer varsa önce ona, en son bitişe dokunun.');
      } catch (e) {
        yaz('#astarIpucu', `Yol ağı yüklenemedi: ${e.message}`);
        return;
      }
    }
    if (durum.acikKart === 'rota' && rotaSekme === 'astar') sahne.yolAgiGoster(yolAgiCizgileri);
  } else {
    sahne.yolAgiGoster(null);
  }
  astarCiz();
  if (acik && rotaSekme === 'davranis' && !durum.davranislar.yuklendi) await davranislariYukle();
}

// Kolay rota: başlangıç her zaman aracın şu anki konumu (GPS yoksa park yeri).
// Kullanıcı yalnızca bitişe dokunur; araya dokunduğu her nokta ara nokta olur,
// son dokunulan nokta bitiştir. Her dokunuşta A* kendiliğinden yeniden hesaplanır.
function aracKonumu() {
  return sahne.aracKonumu();
}

function astarPinleri() {
  const { noktalar } = durum.astar;
  const n = noktalar.length;
  const arac = aracKonumu();
  const pinler = [{ lat: arac.lat, lon: arac.lon, etiket: 'Araç', renk: '#16a34a' }];
  noktalar.forEach(([lat, lon], i) => pinler.push({
    lat, lon,
    etiket: i === n - 1 ? 'Bitiş' : String(i + 1),
    renk: i === n - 1 ? '#dc2626' : '#2563eb',
  }));
  return pinler;
}

function astarCiz() {
  const { noktalar, rota } = durum.astar;
  const n = noktalar.length;
  // Panel (X ile) kapansa da çizilen rota ve noktalar haritada kalır; kaydedilince ya da temizlenince silinir
  sahne.pinlerGoster('astarPin', n ? astarPinleri() : null);
  sahne.rotaKatmani('astar', rota || null, 0xf97316, 1.0, 0.11);
  const liste = $('#astarNoktalar');
  liste.innerHTML = '';
  if (n) {
    const ogeler = [['Araç (başlangıç)', '#16a34a'], ...noktalar.map((_, i) => (
      i === n - 1 ? ['Bitiş', '#dc2626'] : [`${i + 1}. ara nokta`, '#2563eb']))];
    for (const [ad, renk] of ogeler) {
      const li = document.createElement('li');
      const nokta = document.createElement('i');
      nokta.style.background = renk;
      li.append(nokta, document.createTextNode(ad));
      liste.append(li);
    }
  }
  $('#btnAstarGeri').disabled = n === 0;
  $('#btnAstarTemizle').disabled = n === 0;
  $('#btnAstarKaydet').disabled = !rota;
  yaz('#astarUzunluk', durum.astar.hesaplaniyor ? 'Hesaplanıyor…'
    : rota ? `${mesafe(durum.astar.uzunluk)} · ${rota.length} nokta` : (durum.astar.hata || ''));
}

let astarSira = 0;
async function astarHesapla() {
  const { noktalar } = durum.astar;
  if (!noktalar.length) {
    durum.astar.rota = null;
    durum.astar.hata = '';
    astarCiz();
    return;
  }
  const sira = ++astarSira;
  const arac = aracKonumu();
  durum.astar.hesaplaniyor = true;
  durum.astar.hata = '';
  astarCiz();
  try {
    const v = await post('/api/rota/planla', { noktalar: [[arac.lat, arac.lon], ...noktalar] });
    if (sira !== astarSira) return;   // daha yeni bir dokunuş var
    durum.astar.rota = v.rota;
    durum.astar.uzunluk = v.uzunluk;
  } catch (err) {
    if (sira !== astarSira) return;
    // Sunucu hangi noktanın bağlanamadığını söyler (0 = araç): o nokta eklenmez, önceki rota kalır
    const hatali = err.veri?.hatali;
    if (Number.isInteger(hatali) && hatali >= 1 && hatali <= durum.astar.noktalar.length) {
      durum.astar.noktalar.splice(hatali - 1, 1);
      durum.astar.hata = '';
      bildir(err.message, 'hata');
      durum.astar.hesaplaniyor = false;
      astarCiz();
      if (durum.astar.noktalar.length) astarHesapla();
      else { durum.astar.rota = null; astarCiz(); }
      return;
    }
    durum.astar.rota = null;
    durum.astar.hata = err.message;
    bildir(err.message, 'hata');
  } finally {
    if (sira === astarSira) {
      durum.astar.hesaplaniyor = false;
      astarCiz();
    }
  }
}

const ASTAR_NOKTA_MAKS = 100;

function haritaTik(lat, lon) {
  if (durum.secim === 'astar') {
    if (durum.astar.noktalar.length >= ASTAR_NOKTA_MAKS) {
      bildir(`En fazla ${ASTAR_NOKTA_MAKS} nokta konabilir. Rotayı kaydedin ya da noktaları temizleyin.`, 'hata');
      return;
    }
    durum.astar.noktalar.push([lat, lon]);
    durum.astar.rota = null;
    astarHesapla();
  } else if (durum.secim === 'davranis') {
    davranisNoktasiEkle(lat, lon);
  }
}

$('#btnAstarGeri').addEventListener('click', () => {
  durum.astar.noktalar.pop();
  durum.astar.rota = null;
  astarHesapla();
});
$('#btnAstarTemizle').addEventListener('click', () => {
  durum.astar = { noktalar: [], rota: null };
  astarCiz();
});
$('#btnAstarKaydet').addEventListener('click', async () => {
  const rota = durum.astar.rota;
  if (!rota) return;
  const tamam = await onayIste(
    `${rota.length} noktalık A* rotası (${mesafe(durum.astar.uzunluk)}) navigation/gps_log.csv dosyasına hedef rota olarak kaydedilsin mi? Önceki hedef rotanın yerine geçer.`,
    { baslik: 'Rotayı kaydet', eylem: 'Kaydet' });
  if (!tamam) return;
  try {
    await post('/api/rota/kaydet', { rota });
    bildir('A* rotası hedef rota olarak kaydedildi');
    // Virajların engel kapat/aç davranışlarını sunucu kendiliğinden üretir; liste yenilenir
    setTimeout(virajDavranislariniTazele, 1500);
    durum.astar = { noktalar: [], rota: null };
    astarCiz();
  } catch (e) {
    bildir(`Kaydedilemedi: ${e.message}`, 'hata');
  }
});

// Davranışlar
async function davranislariYukle() {
  try {
    const v = await api('/api/davranislar');
    durum.davranislar = { bekleme: v.bekleme, aksiyon: v.aksiyon, viraj: v.viraj || [], degisti: false, yuklendi: true };
  } catch (e) {
    bildir(`Davranışlar okunamadı: ${e.message}`, 'hata');
  }
  davranisListesiCiz();
}

function davranisSatirlari() {
  const d = durum.davranislar;
  return [
    ...d.bekleme.map(([lat, lon, sn], i) => ({ tur: 'bekle', lat, lon, sn, dizi: 'bekleme', i })),
    ...d.aksiyon.map(([lat, lon, tur], i) => ({ tur, lat, lon, dizi: 'aksiyon', i })),
    ...(d.viraj || []).map(([lat, lon, tur, kaynak], i) => ({ tur, lat, lon, dizi: 'viraj', i, otomatik: true, kaynak })),
  ];
}

// Haritadaki kısa etiketler (uzun adlar listede kalır)
const DAVRANIS_KISA = {
  engel_kapat: 'Engel kapalı', engel_ac: 'Engel açık', lidar_kapat: 'LiDAR kapalı', lidar_ac: 'LiDAR açık',
  geri_vites: 'Geri vites', ileri_vites: 'İleri vites',
};

function davranisPinleri() {
  // Aynı noktadaki (≈1 m) otomatik davranışlar tek pinde birleşir: "LiDAR kapalı · Engel kapalı"
  const pinler = [];
  const otomatikGruplar = new Map();
  for (const s of davranisSatirlari()) {
    const ad = s.tur === 'bekle' ? `Bekle ${s.sn} sn` : (DAVRANIS_KISA[s.tur] || DAVRANIS[s.tur]?.ad || s.tur);
    const renk = DAVRANIS[s.tur]?.renk || '#64748b';
    if (!s.otomatik) { pinler.push({ lat: s.lat, lon: s.lon, renk, etiket: ad }); continue; }
    const anahtar = `${s.lat.toFixed(5)},${s.lon.toFixed(5)}`;
    const g = otomatikGruplar.get(anahtar) || { lat: s.lat, lon: s.lon, renk, adlar: [], kaynak: s.kaynak };
    g.adlar.push(ad);
    otomatikGruplar.set(anahtar, g);
  }
  for (const g of otomatikGruplar.values()) {
    pinler.push({ lat: g.lat, lon: g.lon, renk: g.renk, etiket: `${g.kaynak === 'park' ? 'Park: ' : ''}${g.adlar.join(' · ')}` });
  }
  sahne.pinlerGoster('davranis', pinler);
}

function davranisListesiCiz() {
  const kap = $('#davranisListesi');
  kap.innerHTML = '';
  const satirlar = davranisSatirlari();
  $('#btnDavranisKaydet').disabled = !durum.davranislar.degisti;
  davranisPinleri();
  if (!satirlar.length) {
    kap.innerHTML = '<p class="bos-satir">Henüz davranış noktası yok.</p>';
    return;
  }
  for (const s of satirlar) {
    const satir = document.createElement('div');
    satir.className = 'davranis';
    const nokta = document.createElement('i');
    nokta.style.background = DAVRANIS[s.tur]?.renk || '#64748b';
    const sol = document.createElement('div');
    const secim = document.createElement('select');
    secim.setAttribute('aria-label', 'Davranış türü');
    for (const [k, d] of Object.entries(DAVRANIS)) secim.add(new Option(d.ad, k, false, k === s.tur));
    secim.disabled = !!s.otomatik;
    secim.addEventListener('change', () => davranisTuruDegistir(s, secim.value));
    const konum = document.createElement('span');
    konum.className = 'konum';
    konum.textContent = ` ${s.lat.toFixed(6)}, ${s.lon.toFixed(6)}${s.otomatik ? (s.kaynak === 'park' ? ' · park girişi (otomatik)' : ' · viraj (otomatik)') : ''}`;
    sol.append(secim, konum);
    const sure = document.createElement('span');
    if (s.tur === 'bekle') {
      const g = document.createElement('input');
      g.type = 'number'; g.min = '0'; g.max = '3600'; g.step = '1'; g.value = String(s.sn);
      g.setAttribute('aria-label', 'Bekleme süresi (sn)');
      g.addEventListener('change', () => {
        const deger = Number(g.value);
        if (!(deger >= 0 && deger <= 3600)) { g.value = String(s.sn); return; }
        durum.davranislar.bekleme[s.i][2] = deger;
        durum.davranislar.degisti = true;
        davranisListesiCiz();
      });
      sure.append(g, document.createTextNode(' sn'));
    }
    const git = document.createElement('button');
    git.type = 'button'; git.className = 'servis-gunluk'; git.textContent = 'Göster';
    git.addEventListener('click', () => sahne.konumaOdakla?.(s.lat, s.lon));
    const sil = document.createElement('button');
    sil.type = 'button'; sil.className = 'sil'; sil.textContent = 'Sil';
    if (s.otomatik) sil.title = 'Bu rota için yeniden eklenmez (rota değişince baştan üretilir)';
    sil.addEventListener('click', async () => {
      if (s.otomatik) {                       // sunucudaki otomatik viraj davranışı: sunucuda silinir
        try {
          await post('/api/davranislar/viraj-sil', { lat: s.lat, lon: s.lon, tur: s.tur });
          await virajDavranislariniTazele();
        } catch (e) { bildir(`Silinemedi: ${e.message}`, 'hata'); }
        return;
      }
      durum.davranislar[s.dizi].splice(s.i, 1);
      durum.davranislar.degisti = true;
      davranisListesiCiz();
    });
    satir.append(nokta, sol, sure, git, sil);
    kap.append(satir);
  }
}

function davranisTuruDegistir(s, yeni) {
  const d = durum.davranislar;
  d[s.dizi].splice(s.i, 1);
  if (yeni === 'bekle') d.bekleme.push([s.lat, s.lon, 5]);
  else d.aksiyon.push([s.lat, s.lon, yeni]);
  d.degisti = true;
  davranisListesiCiz();
}

// Dokunulan yeri hedef rotanın en yakın noktasına yapıştır
function rotayaYapistir(lat, lon) {
  let enIyi = null, enIyiM = Infinity;
  const k = Math.cos(lat * Math.PI / 180) * 111320;
  for (const [la, lo] of durum.hedefRota) {
    const m = Math.hypot((la - lat) * 111320, (lo - lon) * k);
    if (m < enIyiM) { enIyiM = m; enIyi = [la, lo]; }
  }
  return enIyiM <= 15 ? enIyi : null;
}

function davranisNoktasiEkle(lat, lon) {
  durum.secim = null;
  $('#btnDavranisEkle').setAttribute('aria-pressed', 'false');
  yaz('#davranisIpucu', 'Noktalar hedef rotanın üzerine yerleşir. Araç bu noktalara 1 m yaklaşınca davranış uygulanır.');
  const p = durum.hedefRota.length ? rotayaYapistir(lat, lon) : null;
  if (!p) {
    bildir('Dokunduğunuz yer hedef rotadan 15 m’den uzak; rotanın üzerine dokunun.', 'hata');
    return;
  }
  const tur = $('#davranisTuru').value;
  if (tur === 'bekle') durum.davranislar.bekleme.push([p[0], p[1], 5]);
  else durum.davranislar.aksiyon.push([p[0], p[1], tur]);
  durum.davranislar.degisti = true;
  davranisListesiCiz();
}

$('#btnDavranisEkle').addEventListener('click', (e) => {
  if (!durum.hedefRota.length) {
    bildir('Önce bir hedef rota oluşturun (A* rota çiz).', 'hata');
    return;
  }
  durum.secim = 'davranis';
  e.currentTarget.setAttribute('aria-pressed', 'true');
  yaz('#davranisIpucu', `Haritada hedef rotanın üzerine dokunun: “${DAVRANIS[$('#davranisTuru').value].ad}” eklenecek.`);
});
$('#btnDavranisKaydet').addEventListener('click', async () => {
  try {
    await post('/api/davranislar', { bekleme: durum.davranislar.bekleme, aksiyon: durum.davranislar.aksiyon });
    durum.davranislar.degisti = false;
    davranisListesiCiz();
    bildir('Davranışlar kaydedildi');
  } catch (e) {
    bildir(`Kaydedilemedi: ${e.message}`, 'hata');
  }
});
$('#btnDavranisTemizle').addEventListener('click', async () => {
  const tamam = await onayIste(
    'Tüm bekleme/aksiyon noktaları ve gps_log.csv hedef rotası silinecek. Bu geri alınamaz.',
    { baslik: 'Hepsini temizle', eylem: 'Temizle' });
  if (!tamam) return;
  try {
    await post('/api/davranislar/temizle');
    durum.davranislar = { bekleme: [], aksiyon: [], degisti: false, yuklendi: true };
    davranisListesiCiz();
    bildir('Davranışlar ve hedef rota temizlendi');
  } catch (e) {
    bildir(e.message, 'hata');
  }
});

// ------------------------------------------------------------ ayarlar (Nav2 + servo)
let servoZamanlayici = null;

// Ayarlar: araç ölçüleri, dönüş, Nav2 kaçış ve durma mesafeleri (Rust: ayarlar.rs)
function hesapCiz(hesap) {
  const ul = $('#ayarHesap');
  ul.innerHTML = '';
  for (const h of hesap || []) {
    const li = document.createElement('li');
    li.dataset.durum = h.durum;
    const a = document.createElement('span'); a.textContent = h.etiket;
    const b = document.createElement('span'); b.textContent = h.metin;
    li.append(a, b);
    ul.append(li);
  }
}

function ayarDegerleri() {
  const govde = {};
  for (const g of document.querySelectorAll('#ayarGruplari input[data-anahtar]')) {
    const d = Number(g.value);
    if (g.value !== '' && Number.isFinite(d)) govde[g.dataset.anahtar] = d;
  }
  return govde;
}

/** Kaydedilen ölçüleri 3B sahneye uygular (araç kutusu, ZED ve Nav2 çizgileri). */
function sahneyeUygula(v) {
  const d = {};
  for (const g of v.gruplar || []) for (const a of g.ayarlar) d[a.anahtar] = a.deger;
  sahne.olculeriAyarla?.({
    genislik: d.arac_genislik_m, on: d.arac_on_m, arka: d.arac_arka_m,
    zed: d.zed_durma_m, kacinma: d.collision_horizon_m, ufuk: d.guvenlik_ufuk_m, pay: d.footprint_padding,
  });
}

let hesapZamanlayici = null;
async function ayarlariYukle() {
  try {
    const v = await api('/api/ayarlar');
    const kap = $('#ayarGruplari');
    kap.innerHTML = '';
    for (const grup of v.gruplar) {
      const bolum = document.createElement('section');
      bolum.className = 'ayar-bolum';
      const h = document.createElement('h3');
      h.textContent = grup.ad;
      const izgara = document.createElement('div');
      izgara.className = 'ayar-izgara';
      for (const a of grup.ayarlar) {
        const l = document.createElement('label');
        const ad = document.createElement('span'); ad.className = 'ayar-ad'; ad.textContent = a.etiket;
        const g = document.createElement('input');
        g.type = 'number'; g.step = String(a.adim); g.min = String(a.min); g.max = String(a.max);
        g.value = String(a.deger);
        g.dataset.anahtar = a.anahtar;
        g.setAttribute('aria-label', `${a.etiket} (${a.birim})`);
        g.addEventListener('input', () => {
          clearTimeout(hesapZamanlayici);
          hesapZamanlayici = setTimeout(async () => {
            try { hesapCiz((await post('/api/ayarlar/hesap', ayarDegerleri())).hesap); }
            catch (e) { hesapCiz([{ etiket: 'Hesap', metin: e.message, durum: 'tehlike' }]); }
          }, 250);
        });
        const birim = document.createElement('span'); birim.className = 'birim'; birim.textContent = a.birim;
        const ac = document.createElement('small'); ac.textContent = a.aciklama;
        l.append(ad, g, birim, ac);
        izgara.append(l);
      }
      bolum.append(h, izgara);
      kap.append(bolum);
    }
    hesapCiz(v.hesap);
    sahneyeUygula(v);
  } catch (e) {
    bildir(`Ayarlar okunamadı: ${e.message}`, 'hata');
  }
  await servoTazele(true);
  clearInterval(servoZamanlayici);
  servoZamanlayici = setInterval(() => {
    if (durum.acikKart !== 'ayarlar') { clearInterval(servoZamanlayici); return; }
    servoTazele(false);
  }, 1500);
}

$('#btnAyarKaydet').addEventListener('click', async () => {
  try {
    const v = await post('/api/ayarlar', ayarDegerleri());
    hesapCiz(v.hesap);
    sahneyeUygula(v);
    bildir('Ayarlar kaydedildi; Nav2, ZED ve güvenlik servisleri yeniden başlatılınca uygulanır');
  } catch (e) {
    bildir(`Kaydedilemedi: ${e.message}`, 'hata');
  }
});

async function servoTazele(listeKur) {
  let v;
  try { v = await api('/api/servo'); } catch (e) { yaz('#servoDurum', e.message, 'tehlike'); return; }
  yaz('#servoDurum', v.durum, v.bagli ? 'iyi' : 'uyari');
  if (!listeKur) return;
  const kap = $('#servoListesi');
  kap.innerHTML = '';
  for (const s of v.servolar) {
    const satir = document.createElement('div');
    satir.className = 'servo';
    const ad = document.createElement('strong');
    ad.innerHTML = `S${s.no}<small>GPIO ${s.pin}</small>`;
    const kay = document.createElement('input');
    kay.type = 'range'; kay.min = String(v.min); kay.max = String(v.max); kay.step = '1'; kay.value = String(s.baslangic);
    kay.setAttribute('aria-label', `S${s.no} konumu`);
    const sayi = document.createElement('input');
    sayi.type = 'number'; sayi.min = String(v.min); sayi.max = String(v.max); sayi.step = '1'; sayi.value = String(s.baslangic);
    sayi.setAttribute('aria-label', `S${s.no} µs`);
    const gonder = document.createElement('button');
    gonder.type = 'button'; gonder.className = 'btn'; gonder.textContent = 'Gönder';
    kay.addEventListener('input', () => { sayi.value = kay.value; });
    sayi.addEventListener('input', () => { kay.value = sayi.value; });
    const yolla = async () => {
      const deger = Number(sayi.value);
      if (!(deger >= v.min && deger <= v.max)) { bildir(`S${s.no}: ${v.min}–${v.max} µs arasında olmalı.`, 'hata'); return; }
      try {
        await post('/api/servo', { no: s.no, deger });
        servoTazele(false);
      } catch (e) {
        bildir(e.message, 'hata');
      }
    };
    kay.addEventListener('change', yolla);
    gonder.addEventListener('click', yolla);
    satir.append(ad, kay, sayi, gonder);
    kap.append(satir);
  }
}


// ------------------------------------------------------------ elle sürüşle rota kaydı
let kayitZamanlayici = null;
function kayitGoster(k) {
  $('#btnKayitBaslat').hidden = k.aktif;
  $('#btnKayitDurdur').hidden = !k.aktif;
  $('#btnKayitIptal').hidden = !k.aktif;
  yaz('#kayitDurum', k.aktif
    ? `Kayıtta · ${k.nokta} nokta · ${mesafe(k.mesafe)} · aracı sürmeye devam edin`
    : 'Kayıt kapalı · aracı elle sürerken GPS izi kaydedilir');
}
async function kayitTazele() {
  try { kayitGoster(await api('/api/rota/kayit')); } catch { /* sunucu yoksa sessiz */ }
}
$('#btnKayitBaslat').addEventListener('click', async () => {
  try {
    await post('/api/rota/kayit/baslat');
    bildir('Kayıt başladı: aracı elle sürün');
    kayitTazele();
    clearInterval(kayitZamanlayici);
    kayitZamanlayici = setInterval(kayitTazele, 1000);
  } catch (e) { bildir(`Başlatılamadı: ${e.message}`, 'hata'); }
});
$('#btnKayitDurdur').addEventListener('click', async () => {
  try {
    const s = await post('/api/rota/kayit/durdur');
    clearInterval(kayitZamanlayici);
    bildir(`Rota kaydedildi: ${s.nokta} nokta · ${mesafe(s.mesafe)}. GPS rota takibini başlatınca araç bu rotayı sürer.`);
    kayitTazele();
  } catch (e) { bildir(`Kaydedilemedi: ${e.message}`, 'hata'); kayitTazele(); }
});
$('#btnKayitIptal').addEventListener('click', async () => {
  try { await post('/api/rota/kayit/iptal'); } catch { /* yut */ }
  clearInterval(kayitZamanlayici);
  kayitTazele();
});
kayitTazele();

// ------------------------------------------------------------ açılışta mod seçimi (normal / simülasyon)
async function modSor() {
  let m;
  try { m = await api('/api/mod'); } catch { return; }
  durum.mod = m.mod;
  if (m.mod) return;          // komut satırından ya da ekransız zaten seçilmiş
  const pencere = $('#modPenceresi');
  const hata = $('#modHata');
  // Her ortamda yalnız çalışabilen seçenek açık: Docker'da ROS var Gazebo yok, bilgisayarda tersi
  // Bu ortamda olmayan seçenek, kısayol betiği varsa (devret) yine seçilebilir: pencere kapanıp doğrusu açılır
  const simAcik = m.sim_mumkun || m.devret, normalAcik = m.ros_var || m.devret;
  $('#modSim').disabled = !simAcik;
  $('#modNormal').disabled = !normalAcik;
  if (!m.sim_mumkun) yaz('#modSimNot', m.devret
    ? 'Gazebo bu bilgisayarda açılır; bu pencere kapanıp simülasyon penceresi açılır.'
    : 'Bu ortamda Gazebo yok. Simülasyon için "OGACA Simülasyon" kısayolunu açın.');
  if (!m.ros_var) yaz('#modNormalNot', m.devret
    ? 'ROS 2 Docker içinde çalışır; bu pencere kapanıp Docker penceresi açılır.'
    : 'Bu ortamda ROS 2 yok. Normal mod için "OGACA" kısayolunu (Docker) açın.');
  pencere.addEventListener('cancel', (e) => e.preventDefault());   // Esc ile geçilemez: seçim şart
  const sec = async (mod) => {
    $('#modNormal').disabled = $('#modSim').disabled = true;
    hata.hidden = true;
    try {
      await post('/api/mod', { mod });
      const baskaOrtam = (mod === 'sim' && !m.sim_mumkun) || (mod === 'normal' && !m.ros_var);
      if (baskaOrtam) {          // pencere birazdan kapanır, doğru ortam kendiliğinden açılır
        $('#modBaslik').textContent = mod === 'sim' ? 'Simülasyon açılıyor…' : 'Normal mod açılıyor…';
        return;
      }
      pencere.close();
      bildir(mod === 'sim'
        ? 'Simülasyon açılıyor; hazır olunca "Otonom sür" ile başlatın.'
        : 'Normal mod: servisleri Servisler bölümünden başlatın.');
    } catch (e) {
      hata.textContent = e.message;
      hata.hidden = false;
      $('#modNormal').disabled = !normalAcik;
      $('#modSim').disabled = !simAcik;
    }
  };
  $('#modNormal').addEventListener('click', () => sec('normal'));
  $('#modSim').addEventListener('click', () => sec('sim'));
  pencere.showModal();
  (normalAcik ? $('#modNormal') : $('#modSim')).focus();
}
modSor();

// ------------------------------------------------------------ kamera görüntüleri
// Her kamera kendi hızında akar: kare inince hemen sonrakini ister (eskiden sabit 500 ms'de bir
// src değişiyordu: saniyede 2 kare ve titreme). Kart kapalıyken ya da pencere gizliyken çekilmez.
const kameraMesgul = new Set();
async function kameraKaresi(fig) {
  const ad = fig.dataset.kamera;
  if (kameraMesgul.has(ad)) return;
  kameraMesgul.add(ad);
  try {
    const yanit = await fetch(`/api/kamera/${ad}?t=${Date.now()}`, { cache: 'no-store' });
    if (!yanit.ok) return;
    const url = URL.createObjectURL(await yanit.blob());
    const img = fig.querySelector('img');
    const eski = img.src;
    img.onload = () => { img.hidden = false; fig.querySelector('span').hidden = true; };
    img.src = url;
    if (eski.startsWith('blob:')) URL.revokeObjectURL(eski);
  } catch { /* sunucu yoksa sonraki turda tekrar */ } finally {
    kameraMesgul.delete(ad);
  }
}
setInterval(() => {
  if (durum.acikKart !== 'kameralar' || document.hidden) return;
  for (const fig of document.querySelectorAll('.kamera')) {
    if (durum.kameralar?.[fig.dataset.kamera]) kameraKaresi(fig);
  }
}, 50);

// ------------------------------------------------------------ paneli gizle/göster oku
// Her panelin kapat (×) düğmesinin yanına ok eklenir: paneli başlık çubuğuna daraltır, haritayı açar.
// Panel açık kaldığı için rota çizimi sürer; noktalar eklendikçe harita panelin altında kalmaz.
for (const kapat of document.querySelectorAll('.kart-eylem .kapat')) {
  const ok = document.createElement('button');
  ok.className = 'daralt';
  ok.type = 'button';
  ok.title = 'Paneli gizle / göster';
  ok.setAttribute('aria-label', 'Paneli gizle');
  ok.textContent = '⌄';
  ok.addEventListener('click', () => {
    const daraldi = ok.closest('.kart').toggleAttribute('data-daralmis');
    ok.textContent = daraldi ? '⌃' : '⌄';
    ok.setAttribute('aria-label', daraldi ? 'Paneli göster' : 'Paneli gizle');
  });
  kapat.before(ok);
}

// ------------------------------------------------------------ viraj işaretleri
// Hedef rotanın GPS noktalarından bulunan viraj bölgeleri haritada "V1, V2, ..." diye işaretlenir.
function virajlariIsaretle(liste) {
  const pinler = (liste || []).map(([lat, lon], i) => ({ lat, lon, etiket: `V${i + 1}`, renk: '#f59e0b' }));
  sahne.pinlerGoster('viraj', pinler.length ? pinler : null);
}

// ------------------------------------------------------------ viraj davranışları (otomatik)
// Hedef rotanın virajları için sunucu "Engel algılama kapalı" (virajdan 10 m önce) ve "açık" (viraj bitince 3 m sonra)
// davranışlarını kendisi üretir (rota değişince yenilenir). Türü değiştirilemez ama Sil ile kaldırılabilir.
async function virajDavranislariniTazele() {
  try {
    const v = await api('/api/davranislar');
    durum.davranislar.viraj = v.viraj || [];
    davranisPinleri();
    if (durum.acikKart === 'rota') davranisListesiCiz();
  } catch { /* sunucu yoksa sonra */ }
}
