// Trafik tabelası çizimleri (Canvas 2D). Hem ekrandaki tabela göstergesi
// hem de 3D sahnedeki tabela direği aynı çizimi kullanır.
// Genel trafik işareti biçimleri: yasak = kırmızı çerçeveli daire,
// mecburi = mavi daire, uyarı = kırmızı çerçeveli üçgen.

export const TABELA_ADLARI = {
  dur: 'Dur',
  isik_kirmizi: 'Kırmızı ışık',
  isik_yesil: 'Yeşil ışık',
  yaya: 'Yaya geçidi',
  girilmez: 'Girilmez',
  park_yasak: 'Park yasak',
  saga_donulmez: 'Sağa dönülmez',
  sola_donulmez: 'Sola dönülmez',
  ileri_mecburi: 'İleri mecburi',
  sag_mecburi: 'Sağa mecburi',
  sol_mecburi: 'Sola mecburi',
  ileri_sag: 'İleri veya sağ',
  ileri_sol: 'İleri veya sol',
  ileriden_saga: 'İleriden sağa',
  ileriden_sola: 'İleriden sola',
  durak: 'Durak',
  calisma: 'Yol çalışması',
  kavsak: 'Kavşak',
  tunel: 'Tünel',
  engel: 'Engel',
};

const KIRMIZI = '#d7262e';
const MAVI = '#1f5fbf';
const BEYAZ = '#ffffff';
const SIYAH = '#16181b';

function daire(c, x, y, r, dolgu, cizgi, kalinlik) {
  c.beginPath();
  c.arc(x, y, r, 0, Math.PI * 2);
  if (dolgu) { c.fillStyle = dolgu; c.fill(); }
  if (cizgi) { c.lineWidth = kalinlik; c.strokeStyle = cizgi; c.stroke(); }
}

// Gövde + uç: (x,y)'den açıyla (0 = yukarı, saat yönünde) uzunluk kadar ok
function ok(c, x, y, aci, uzunluk, kalinlik, renk) {
  const ux = Math.sin(aci), uy = -Math.cos(aci);
  const ex = x + ux * uzunluk, ey = y + uy * uzunluk;
  c.strokeStyle = renk;
  c.fillStyle = renk;
  c.lineWidth = kalinlik;
  c.lineCap = 'butt';
  c.beginPath();
  c.moveTo(x, y);
  c.lineTo(ex - ux * kalinlik * 1.2, ey - uy * kalinlik * 1.2);
  c.stroke();
  const px = -uy, py = ux;
  const u = kalinlik * 1.7;
  c.beginPath();
  c.moveTo(ex, ey);
  c.lineTo(ex - ux * u * 1.3 + px * u, ey - uy * u * 1.3 + py * u);
  c.lineTo(ex - ux * u * 1.3 - px * u, ey - uy * u * 1.3 - py * u);
  c.closePath();
  c.fill();
}

// Kıvrılan ok: önce yukarı, sonra sağa/sola
function donusOku(c, x, y, yon, boy, kalinlik, renk) {
  const yukari = boy * 0.45;
  c.strokeStyle = renk;
  c.lineWidth = kalinlik;
  c.lineJoin = 'round';
  c.beginPath();
  c.moveTo(x, y + boy * 0.4);
  c.lineTo(x, y - yukari * 0.3);
  c.stroke();
  ok(c, x, y - yukari * 0.3, yon * Math.PI / 2, boy * 0.42, kalinlik, renk);
}

function ucgen(c, s, ic) {
  const m = s / 2;
  c.beginPath();
  c.moveTo(m, s * 0.1);
  c.lineTo(s * 0.94, s * 0.86);
  c.lineTo(s * 0.06, s * 0.86);
  c.closePath();
  c.fillStyle = BEYAZ;
  c.fill();
  c.lineWidth = s * 0.08;
  c.lineJoin = 'round';
  c.strokeStyle = KIRMIZI;
  c.stroke();
  c.save();
  ic();
  c.restore();
}

/** `tur` tabelasını s×s piksellik alana çizer. Bilinmeyen türde false döner. */
export function tabelaCiz(c, tur, s) {
  const m = s / 2;
  c.clearRect(0, 0, s, s);
  c.save();
  switch (tur) {
    case 'dur': {
      const r = s * 0.47;
      c.beginPath();
      for (let i = 0; i < 8; i++) {
        const a = Math.PI / 8 + i * Math.PI / 4;
        c.lineTo(m + r * Math.cos(a), m + r * Math.sin(a));
      }
      c.closePath();
      c.fillStyle = KIRMIZI;
      c.fill();
      c.lineWidth = s * 0.035;
      c.strokeStyle = BEYAZ;
      c.stroke();
      c.fillStyle = BEYAZ;
      c.font = `800 ${Math.round(s * 0.28)}px system-ui, sans-serif`;
      c.textAlign = 'center';
      c.textBaseline = 'middle';
      c.fillText('DUR', m, m + s * 0.01);
      break;
    }
    case 'isik_kirmizi':
    case 'isik_yesil': {
      const w = s * 0.42, h = s * 0.92, x = m - w / 2, y = s * 0.04;
      c.fillStyle = SIYAH;
      c.beginPath();
      c.roundRect(x, y, w, h, w * 0.3);
      c.fill();
      const lambalar = ['#d7262e', '#f0b429', '#22c55e'];
      lambalar.forEach((renk, i) => {
        const yanik = (tur === 'isik_kirmizi' && i === 0) || (tur === 'isik_yesil' && i === 2);
        daire(c, m, y + h * (0.18 + i * 0.32), w * 0.3, yanik ? renk : '#2f3338');
        if (yanik) {
          c.globalAlpha = 0.35;
          daire(c, m, y + h * (0.18 + i * 0.32), w * 0.42, renk);
          c.globalAlpha = 1;
        }
      });
      break;
    }
    case 'girilmez':
      daire(c, m, m, s * 0.47, KIRMIZI);
      c.fillStyle = BEYAZ;
      c.fillRect(s * 0.18, m - s * 0.08, s * 0.64, s * 0.16);
      break;
    case 'park_yasak':
      daire(c, m, m, s * 0.42, MAVI, KIRMIZI, s * 0.1);
      c.strokeStyle = KIRMIZI;
      c.lineWidth = s * 0.09;
      c.beginPath();
      c.moveTo(m - s * 0.28, m - s * 0.28);
      c.lineTo(m + s * 0.28, m + s * 0.28);
      c.stroke();
      break;
    case 'saga_donulmez':
    case 'sola_donulmez': {
      daire(c, m, m, s * 0.42, BEYAZ, KIRMIZI, s * 0.1);
      donusOku(c, m - (tur === 'saga_donulmez' ? s * 0.08 : -s * 0.08), m + s * 0.05,
        tur === 'saga_donulmez' ? 1 : -1, s * 0.55, s * 0.07, SIYAH);
      c.strokeStyle = KIRMIZI;
      c.lineWidth = s * 0.08;
      c.beginPath();
      c.moveTo(m - s * 0.3, m - s * 0.3);
      c.lineTo(m + s * 0.3, m + s * 0.3);
      c.stroke();
      break;
    }
    case 'ileri_mecburi':
      daire(c, m, m, s * 0.47, MAVI, BEYAZ, s * 0.03);
      ok(c, m, m + s * 0.3, 0, s * 0.58, s * 0.09, BEYAZ);
      break;
    case 'sag_mecburi':
    case 'sol_mecburi':
      daire(c, m, m, s * 0.47, MAVI, BEYAZ, s * 0.03);
      ok(c, m + (tur === 'sag_mecburi' ? -s * 0.28 : s * 0.28), m,
        tur === 'sag_mecburi' ? Math.PI / 2 : -Math.PI / 2, s * 0.56, s * 0.09, BEYAZ);
      break;
    case 'ileri_sag':
    case 'ileri_sol': {
      const yon = tur === 'ileri_sag' ? 1 : -1;
      daire(c, m, m, s * 0.47, MAVI, BEYAZ, s * 0.03);
      const x = m - yon * s * 0.08;
      ok(c, x, m + s * 0.3, 0, s * 0.56, s * 0.075, BEYAZ);
      ok(c, x, m + s * 0.02, yon * Math.PI / 2, s * 0.3, s * 0.075, BEYAZ);
      break;
    }
    case 'ileriden_saga':
    case 'ileriden_sola':
      daire(c, m, m, s * 0.47, MAVI, BEYAZ, s * 0.03);
      donusOku(c, m - (tur === 'ileriden_saga' ? s * 0.1 : -s * 0.1), m + s * 0.02,
        tur === 'ileriden_saga' ? 1 : -1, s * 0.62, s * 0.08, BEYAZ);
      break;
    case 'yaya':
      c.fillStyle = MAVI;
      c.beginPath();
      c.roundRect(s * 0.04, s * 0.04, s * 0.92, s * 0.92, s * 0.1);
      c.fill();
      c.fillStyle = BEYAZ;
      c.beginPath();
      c.moveTo(m, s * 0.16);
      c.lineTo(s * 0.86, s * 0.82);
      c.lineTo(s * 0.14, s * 0.82);
      c.closePath();
      c.fill();
      c.strokeStyle = SIYAH;
      c.fillStyle = SIYAH;
      c.lineWidth = s * 0.05;
      c.lineCap = 'round';
      daire(c, m + s * 0.02, s * 0.38, s * 0.05, SIYAH);
      c.beginPath();
      c.moveTo(m, s * 0.45); c.lineTo(m - s * 0.03, s * 0.6);
      c.lineTo(m - s * 0.12, s * 0.73);
      c.moveTo(m - s * 0.03, s * 0.6); c.lineTo(m + s * 0.08, s * 0.73);
      c.moveTo(m - s * 0.1, s * 0.52); c.lineTo(m + s * 0.1, s * 0.5);
      c.stroke();
      break;
    case 'durak':
      c.fillStyle = MAVI;
      c.beginPath();
      c.roundRect(s * 0.06, s * 0.06, s * 0.88, s * 0.88, s * 0.1);
      c.fill();
      c.fillStyle = BEYAZ;
      c.font = `800 ${Math.round(s * 0.52)}px system-ui, sans-serif`;
      c.textAlign = 'center';
      c.textBaseline = 'middle';
      c.fillText('D', m, m + s * 0.03);
      break;
    case 'calisma':
    case 'engel':
      ucgen(c, s, () => {
        c.fillStyle = SIYAH;
        c.font = `800 ${Math.round(s * 0.4)}px system-ui, sans-serif`;
        c.textAlign = 'center';
        c.textBaseline = 'middle';
        c.fillText('!', m, s * 0.6);
      });
      break;
    case 'kavsak':
      ucgen(c, s, () => {
        c.strokeStyle = SIYAH;
        c.lineWidth = s * 0.07;
        c.beginPath();
        c.moveTo(m, s * 0.38); c.lineTo(m, s * 0.76);
        c.moveTo(m - s * 0.17, s * 0.56); c.lineTo(m + s * 0.17, s * 0.56);
        c.stroke();
      });
      break;
    case 'tunel':
      ucgen(c, s, () => {
        c.fillStyle = SIYAH;
        c.beginPath();
        c.moveTo(m - s * 0.22, s * 0.76);
        c.lineTo(m - s * 0.22, s * 0.58);
        c.arc(m, s * 0.58, s * 0.22, Math.PI, 0);
        c.lineTo(m + s * 0.22, s * 0.76);
        c.closePath();
        c.fill();
      });
      break;
    default:
      c.restore();
      return false;
  }
  c.restore();
  return true;
}

/** Manevra oku (navigasyon kartı): 'saga' | 'sola' | 'duz' | 'varis' | 'geri_don' */
export function manevraCiz(c, tur, s, renk) {
  const m = s / 2;
  c.clearRect(0, 0, s, s);
  c.save();
  const k = s * 0.11;
  switch (tur) {
    case 'saga':
    case 'sola':
      donusOku(c, m + (tur === 'saga' ? -s * 0.14 : s * 0.14), m + s * 0.06, tur === 'saga' ? 1 : -1, s * 0.78, k, renk);
      break;
    case 'geri_don': {
      c.strokeStyle = renk;
      c.lineWidth = k;
      c.beginPath();
      c.moveTo(m + s * 0.18, m + s * 0.36);
      c.lineTo(m + s * 0.18, m - s * 0.05);
      c.arc(m, m - s * 0.05, s * 0.18, 0, Math.PI, true);
      c.stroke();
      ok(c, m - s * 0.18, m - s * 0.05, Math.PI, s * 0.36, k, renk);
      break;
    }
    case 'varis':
      c.fillStyle = renk;
      c.beginPath();
      c.moveTo(m, s * 0.9);
      c.bezierCurveTo(m - s * 0.42, s * 0.42, m - s * 0.3, s * 0.08, m, s * 0.08);
      c.bezierCurveTo(m + s * 0.3, s * 0.08, m + s * 0.42, s * 0.42, m, s * 0.9);
      c.fill();
      daire(c, m, s * 0.36, s * 0.11, '#ffffff');
      break;
    default:
      ok(c, m, s * 0.88, 0, s * 0.78, k, renk);
  }
  c.restore();
}
