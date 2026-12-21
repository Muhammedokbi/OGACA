// OGACA araç ekranı: 3D sahne.
// Tek WebGL tuvali, iki görünüm: soldaki takip kamerası ve sağdaki parkur
// haritası. Aynı sahne iki kez, makas (scissor) ile ayrı alanlara çizilir.

import * as THREE from './vendor/three.module.js';
import { OrbitControls } from './vendor/OrbitControls.js';
import { tabelaCiz } from './tabelalar.js';

const M_DERECE_LAT = 111320;
const ZINCIR_ARALIGI_M = 2.0;   // parkur noktaları arası bu mesafeden büyükse yeni çizgi
const ADA_KAPANMA_M = 2.0;      // ilk-son noktası bu kadar yakın zincir = kapalı ada
const ARAC_GENISLIK = 1.22;     // guvenlik_kapisi half_width_m * 2
const ARAC_BOY = 2.6;
const GUVENLIK_UFKU_M = 2.0;    // guvenlik_kapisi horizon_m
const LIDAR_YUKSEKLIK = 1.25;
// Nav2 pay çizgisi: footprint yarı genişliği (0.62) + global_costmap footprint_padding (0.20), nav2_params.yaml
const NAV2_PAY_YARI_M = 0.82;
const NAV2_PAY_RENK = 0xef4444;
// ZED durma çizgisi: zed_obstacle_observer bu mesafeden yakın engelde DUR yollar (mesafe<1.5m)
const ZED_DURMA_M = 1.5;   // LiDAR'ın zeminden yüksekliği (m); araçta ölçüp güncelleyin

const PALET = {
  koyu: {
    zemin: 0x1c1f23, ada: 0x2b2f35, adaYan: 0x24272c, cizgi: 0x8a919b,
    hedef: 0x5a7bd6, arac: 0xe9ebee, cam: 0x15191e, iz: 0x6d8fe8,
    hemiUst: 0xd8dde6, hemiAlt: 0x202328, gunes: 0.9, hemi: 1.0,
  },
  acik: {
    zemin: 0xfafafa, ada: 0xd3d7dc, adaYan: 0xc3c8ce, cizgi: 0xa7aeb7,
    hedef: 0x8fa9ec, arac: 0xffffff, cam: 0x2a3038, iz: 0x6d8fe8,
    hemiUst: 0xffffff, hemiAlt: 0xb9bec5, gunes: 1.0, hemi: 1.2,
  },
};

function cssRenk(ad) {
  return getComputedStyle(document.documentElement).getPropertyValue(ad).trim() || '#000';
}

function aciFarki(a, b) {
  return ((b - a + Math.PI * 3) % (Math.PI * 2)) - Math.PI;
}

export class Sahne {
  constructor(tuval) {
    this.tuval = tuval;
    this.renderer = new THREE.WebGLRenderer({ canvas: tuval, antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setScissorTest(true);
    this.renderer.autoClear = false;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;

    this.sahne = new THREE.Scene();
    this.temaAdi = 'koyu';
    this.palet = PALET.koyu;

    this.hemi = new THREE.HemisphereLight(0xffffff, 0x222222, 1.0);
    this.sahne.add(this.hemi);
    this.gunes = new THREE.DirectionalLight(0xffffff, 0.9);
    this.gunes.position.set(-20, 70, 45);
    this.ortam = new THREE.AmbientLight(0xffffff, 0.35);
    this.sahne.add(this.ortam);
    this.sahne.add(this.gunes);

    this.takipKamera = new THREE.PerspectiveCamera(48, 1, 0.1, 400);
    this.haritaKamera = new THREE.PerspectiveCamera(38, 1, 0.5, 4000);
    this.takipSis = new THREE.Fog(0x000000, 16, 58);

    // Bilgiler
    this.merkez = { lat: 40.79, lon: 29.509 };
    this.kosLat = Math.cos(this.merkez.lat * Math.PI / 180);
    this.sinir = { minX: -50, maxX: 50, minZ: -50, maxZ: 50, kosegen: 140 };
    this.hedefRota = [];          // [{x,z}]
    this.hedefKumulatif = [0];
    this.parkurGrubu = new THREE.Group();
    this.sahne.add(this.parkurGrubu);
    this.yolGrubu = new THREE.Group();
    this.sahne.add(this.yolGrubu);
    this.nav2Kimlik = { stable: undefined, escape: undefined };
    this.nav2Mesh = { stable: null, escape: null };
    this.nav2Pay = { stable: null, escape: null };
    // Rota düzenleme katmanları: yol ağı, seçilen noktalar, A* önizleme,
    // davranış noktaları ve anlık (yeniden hesaplanan) rota
    this.planGrubu = new THREE.Group();
    this.sahne.add(this.planGrubu);
    this.katmanlar = {};
    this.raycaster = new THREE.Raycaster();
    this.zeminDuzlemi = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);

    // Araç durumu (yumuşatılmış)
    this.konum = null;            // hedef {x,z}
    this.gorunen = null;          // çizilen {x,z}
    this.yon = 0;                 // radyan, pusula
    this.gorunenYon = 0;
    this.kacinma = null;
    this.iz = [];

    this._aracKur();
    this._izKur();
    this._koridorKur();
    this._zedCizgiKur();

    // Harita kontrolü: sadece harita alanındaki olaylar OrbitControls'a gitsin
    this.haritaAlani = null;
    const filtre = (e) => {
      if (!this.haritaAlani) return;
      const r = this.haritaAlani;
      if (e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom) {
        e.stopImmediatePropagation();
      }
    };
    tuval.addEventListener('pointerdown', filtre);
    tuval.addEventListener('wheel', filtre, { passive: true });
    this.kontrol = new OrbitControls(this.haritaKamera, tuval);
    this.kontrol.enableDamping = true;
    this.kontrol.dampingFactor = 0.12;
    this.kontrol.screenSpacePanning = false;
    this.kontrol.maxPolarAngle = 1.25;
    this.kontrol.minDistance = 8;
    this.kontrol.maxDistance = 900;
    this.takipModu = true;
    this.uc = true;               // 3D mi
    // Tık (seçim) ile sürüklemeyi ayır: kısa ve hareketsizse tık sayılır;
    // sürükleme haritayı elle gezmektir, takip modu kapanır.
    this.onHaritaTik = null;
    let basla = null;
    tuval.addEventListener('pointerdown', (e) => {
      basla = { x: e.clientX, y: e.clientY, t: performance.now() };
    });
    tuval.addEventListener('pointerup', (e) => {
      if (!basla) return;
      const hareket = Math.hypot(e.clientX - basla.x, e.clientY - basla.y);
      if (hareket < 6 && performance.now() - basla.t < 600) {
        const k = this.ekrandanKonum(e.clientX, e.clientY);
        if (k) this.onHaritaTik?.(k.lat, k.lon);
      } else if (hareket >= 6 && this.takipModu) {
        this.takipModu = false;
        this.onTakipDegisti?.(false);
      }
      basla = null;
    });

    this.temaUygula();
    this._haritaVarsayilan();
  }

  // ------------------------------------------------------------ projeksiyon
  izdus(lat, lon) {
    return {
      x: (lon - this.merkez.lon) * M_DERECE_LAT * this.kosLat,
      z: -(lat - this.merkez.lat) * M_DERECE_LAT,
    };
  }

  geriIzdus(x, z) {
    return {
      lat: this.merkez.lat - z / M_DERECE_LAT,
      lon: this.merkez.lon + x / (M_DERECE_LAT * this.kosLat),
    };
  }

  /** Harita alanındaki ekran noktasının zemindeki karşılığı (lat/lon). */
  ekrandanKonum(cx, cy) {
    const r = this.haritaAlani;
    if (!r || cx < r.left || cx > r.right || cy < r.top || cy > r.bottom) return null;
    const ndc = new THREE.Vector2(((cx - r.left) / r.width) * 2 - 1, -((cy - r.top) / r.height) * 2 + 1);
    this.raycaster.setFromCamera(ndc, this.haritaKamera);
    const p = new THREE.Vector3();
    if (!this.raycaster.ray.intersectPlane(this.zeminDuzlemi, p)) return null;
    return this.geriIzdus(p.x, p.z);
  }

  // Konum yokken aracın durduğu yer: hedef rotanın başı, rotaya bakar
  _parkKonumu() {
    const r = this.hedefRota;
    if (r.length >= 2) {
      const b = r[Math.min(r.length - 1, 8)];
      return { x: r[0].x, z: r[0].z, yon: Math.atan2(b.x - r[0].x, -(b.z - r[0].z)) };
    }
    const s = this.sinir;
    return { x: (s.minX + s.maxX) / 2, z: (s.minZ + s.maxZ) / 2, yon: 0 };
  }

  // ------------------------------------------------------------- katmanlar
  _katmanSil(ad) {
    const eski = this.katmanlar[ad];
    if (!eski) return;
    this.planGrubu.remove(eski);
    eski.traverse((o) => {
      o.geometry?.dispose();
      if (o.material && !o.material.userData?.ortak) {   // ortak etiket malzemeleri korunur
        o.material.map?.dispose();
        o.material.dispose();
      }
    });
    delete this.katmanlar[ad];
  }

  _katmanEkle(ad, nesne) {
    this._katmanSil(ad);
    if (!nesne) return;
    this.katmanlar[ad] = nesne;
    this.planGrubu.add(nesne);
  }

  /** A* için kayıtlı yol ağı (null: gizle). */
  yolAgiGoster(cizgiler) {
    if (!cizgiler) return this._katmanSil('ag');
    const konumlar = [];
    for (const c of cizgiler) {
      for (let i = 0; i < c.length - 1; i++) {
        const a = this.izdus(c[i][0], c[i][1]), b = this.izdus(c[i + 1][0], c[i + 1][1]);
        if (Math.hypot(b.x - a.x, b.z - a.z) > 6) continue;
        konumlar.push(a.x, 0.07, a.z, b.x, 0.07, b.z);
      }
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(konumlar, 3));
    const cizgi = new THREE.LineSegments(geo, new THREE.LineBasicMaterial({
      color: 0xf0a43a, transparent: true, opacity: 0.75, depthWrite: false,
    }));
    cizgi.renderOrder = 3;
    this._katmanEkle('ag', cizgi);
  }

  /** Numaralı / etiketli pinler: [{lat, lon, etiket, renk}] */
  pinlerGoster(ad, pinler) {
    if (!pinler || !pinler.length) return this._katmanSil(ad);
    const grup = new THREE.Group();
    for (const pin of pinler) {
      const p = this.izdus(pin.lat, pin.lon);
      const sprite = etiketSprite(pin.etiket, pin.renk);
      sprite.position.set(p.x, 0.6, p.z);
      sprite.renderOrder = 6;
      grup.add(sprite);
    }
    grup.userData.sadeceHarita = true;   // takip kamerasında araç üstünde kalabalık yapmasın
    this._katmanEkle(ad, grup);
  }

  /** Şerit biçiminde rota katmanı (A* önizleme, anlık rota). */
  rotaKatmani(ad, noktalar, renk, genislik, y) {
    if (!noktalar || noktalar.length < 2) {
      this._katmanSil(ad);
      this[`_${ad}Anahtar`] = null;
      return;
    }
    const son = noktalar[noktalar.length - 1];
    const anahtar = `${noktalar.length}:${noktalar[0][0]}:${son[0]}:${son[1]}`;
    if (this[`_${ad}Anahtar`] === anahtar) return;
    this[`_${ad}Anahtar`] = anahtar;
    const p = noktalar.map(([la, lo]) => this.izdus(la, lo));
    const m = new THREE.Mesh(seritGeo([p], genislik, y), new THREE.MeshBasicMaterial({
      color: renk, transparent: true, opacity: 0.95, depthWrite: false, side: THREE.DoubleSide,
    }));
    m.renderOrder = 4;
    this._katmanEkle(ad, m);
  }

  /** Aracın önünde, algılandığı mesafede direk üstünde tabela. */
  tabelaGoster(tur, mesafe) {
    const anahtar = tur ? `${tur}:${mesafe ?? ''}` : null;
    if (anahtar === this._tabelaAnahtar) return;
    this._tabelaAnahtar = anahtar;
    if (this.tabela3d) {
      this.arac.remove(this.tabela3d);
      this.tabela3d.traverse((o) => { o.geometry?.dispose(); o.material?.map?.dispose(); o.material?.dispose(); });
      this.tabela3d = null;
    }
    if (!tur) return;
    const tuvalT = document.createElement('canvas');
    tuvalT.width = tuvalT.height = 256;
    if (!tabelaCiz(tuvalT.getContext('2d'), tur, 256)) return;
    const grup = new THREE.Group();
    const direk = new THREE.Mesh(
      new THREE.CylinderGeometry(0.04, 0.04, 2.0, 8),
      new THREE.MeshStandardMaterial({ color: 0x8a9099, roughness: 0.6 }),
    );
    direk.position.y = 1.0;
    grup.add(direk);
    const doku = new THREE.CanvasTexture(tuvalT);
    doku.colorSpace = THREE.SRGBColorSpace;
    const levha = new THREE.Mesh(
      new THREE.PlaneGeometry(0.9, 0.9),
      new THREE.MeshBasicMaterial({ map: doku, transparent: true, side: THREE.DoubleSide }),
    );
    levha.position.y = 2.2;
    grup.add(levha);
    // Araç koordinatında: sağ kenarın biraz dışında, algılanan mesafe kadar önde
    const ileri = Math.max(2, Math.min(40, mesafe ?? 8));
    grup.position.set(ARAC_GENISLIK / 2 + 0.9, 0, -(ARAC_BOY / 2 + ileri));
    this.tabela3d = grup;
    this.arac.add(grup);
  }

  // ------------------------------------------------------------- parkur
  parkurYukle({ kenarlar = [], hedef_rota = [], bariyerler = [] }, { sadeceRota = false } = {}) {
    if (sadeceRota) { this._hedefRotaKur(hedef_rota); return; }
    // Yeni harita = yeni projeksiyon merkezi: iz ve Nav2 yolları yeniden kurulur
    this.iz = [];
    this.izGeo.setDrawRange(0, 0);
    this.gorunen = null;
    this._gercekKonumVar = false;
    this.nav2Kimlik = { stable: undefined, escape: undefined };
    const kaynak = kenarlar.length ? kenarlar : hedef_rota;
    if (kaynak.length) {
      let minLat = Infinity, maxLat = -Infinity, minLon = Infinity, maxLon = -Infinity;
      for (const [la, lo] of kaynak) {
        if (la < minLat) minLat = la; if (la > maxLat) maxLat = la;
        if (lo < minLon) minLon = lo; if (lo > maxLon) maxLon = lo;
      }
      this.merkez = { lat: (minLat + maxLat) / 2, lon: (minLon + maxLon) / 2 };
      this.kosLat = Math.cos(this.merkez.lat * Math.PI / 180);
    }

    const noktalar = kenarlar.map(([la, lo]) => this.izdus(la, lo));
    let minX = Infinity, maxX = -Infinity, minZ = Infinity, maxZ = -Infinity;
    for (const p of noktalar.length ? noktalar : hedef_rota.map(([la, lo]) => this.izdus(la, lo))) {
      if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
      if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z;
    }
    if (Number.isFinite(minX)) {
      this.sinir = { minX, maxX, minZ, maxZ, kosegen: Math.hypot(maxX - minX, maxZ - minZ) || 100 };
    }

    // Zincirlere ayır: kapalı olanlar ada (yükseltilmiş refüj), açıklar kenar çizgisi
    const zincirler = [];
    let suanki = [];
    for (let i = 0; i < noktalar.length; i++) {
      const p = noktalar[i];
      const o = suanki[suanki.length - 1];
      if (o && Math.hypot(p.x - o.x, p.z - o.z) > ZINCIR_ARALIGI_M) {
        zincirler.push(suanki);
        suanki = [];
      }
      suanki.push(p);
    }
    if (suanki.length) zincirler.push(suanki);

    const adalar = [];
    const cizgiler = [];
    for (const z of zincirler) {
      if (z.length < 2) continue;
      const ilk = z[0], son = z[z.length - 1];
      const kapali = z.length >= 20 && Math.hypot(ilk.x - son.x, ilk.z - son.z) < ADA_KAPANMA_M;
      if (kapali) adalar.push(z);
      cizgiler.push(kapali ? [...z, ilk] : z);
    }

    this.parkurGrubu.clear();
    const s = this.sinir;
    const pay = 400;
    const zemin = new THREE.Mesh(
      new THREE.PlaneGeometry(s.maxX - s.minX + pay * 2, s.maxZ - s.minZ + pay * 2),
      // pay büyük: takip kamerasında zeminin bittiği yer ufukta sisin içinde kalsın
      new THREE.MeshStandardMaterial({ color: this.palet.zemin, roughness: 1 }),
    );
    zemin.rotation.x = -Math.PI / 2;
    zemin.position.set((s.minX + s.maxX) / 2, 0, (s.minZ + s.maxZ) / 2);
    zemin.material.userData.renk = 'zemin';
    this.parkurGrubu.add(zemin);

    if (adalar.length) {
      const ust = new THREE.MeshStandardMaterial({ color: this.palet.ada, roughness: .95 });
      const yan = new THREE.MeshStandardMaterial({ color: this.palet.adaYan, roughness: .95 });
      ust.userData.renk = 'ada'; yan.userData.renk = 'adaYan';
      for (const ada of adalar) {
        const sekil = new THREE.Shape(ada.map(p => new THREE.Vector2(p.x, -p.z)));
        const geo = new THREE.ExtrudeGeometry(sekil, { depth: 0.16, bevelEnabled: false, curveSegments: 1 });
        geo.rotateX(-Math.PI / 2);
        const m = new THREE.Mesh(geo, [ust, yan]);
        this.parkurGrubu.add(m);
      }
    }

    const cizgiMat = new THREE.MeshBasicMaterial({ color: this.palet.cizgi, side: THREE.DoubleSide });
    cizgiMat.userData.renk = 'cizgi';
    this.parkurGrubu.add(new THREE.Mesh(seritGeo(cizgiler, 0.2, 0.03), cizgiMat));

    for (const ad of ['stable', 'escape']) {
      if (this.nav2Mesh[ad]) { this.yolGrubu.remove(this.nav2Mesh[ad]); this.nav2Mesh[ad] = null; }
      this._nav2PaySil(ad);
    }
    this._hedefRotaKur(hedef_rota);
    this._haritaVarsayilan();
    this.bariyerlerGoster(bariyerler);
  }

  /** Pist sınırındaki dubalar: [[lat, lon, yön°, renk 0=kırmızı 1=beyaz], ...]. Gazebo'daki ile aynı OBJ modeli. */
  async bariyerlerGoster(liste) {
    const sira = (this._bariyerSirasi = (this._bariyerSirasi || 0) + 1);
    if (!liste || !liste.length) return;
    this._bariyerGeo ||= {};
    const yukle = (ad) => (this._bariyerGeo[ad] ||= fetch(`model/bariyer/bariyer_${ad}.obj`)
      .then((r) => { if (!r.ok) throw new Error(`bariyer_${ad}.obj`); return r.text(); })
      .then(bariyerGeometri));
    let geoler;
    try {
      geoler = await Promise.all([yukle('kirmizi'), yukle('beyaz')]);
    } catch { return; }                        // model yoksa harita duba olmadan çalışır
    if (sira !== this._bariyerSirasi) return;  // arada başka harita yüklendi
    const dortlu = new THREE.Quaternion(), olcek = new THREE.Vector3(1, 1, 1), konum = new THREE.Vector3();
    const matris = new THREE.Matrix4(), euler = new THREE.Euler();
    [[0, 0xc62828], [1, 0xe9e9e9]].forEach(([renk, hex], k) => {
      const secili = liste.filter((b) => b[3] === renk);
      if (!secili.length) return;
      const mesh = new THREE.InstancedMesh(geoler[k], new THREE.MeshStandardMaterial({ color: hex, roughness: 0.75 }), secili.length);
      secili.forEach(([la, lo, yon], i) => {
        const p = this.izdus(la, lo);
        euler.set(0, (yon * Math.PI) / 180, 0);            // ENU yönü (x'ten saat yönünün tersi) = Y ekseni dönüşü
        dortlu.setFromEuler(euler);
        konum.set(p.x, 0, p.z);
        matris.compose(konum, dortlu, olcek);
        mesh.setMatrixAt(i, matris);
      });
      mesh.instanceMatrix.needsUpdate = true;
      this.parkurGrubu.add(mesh);
    });
  }

  // Hedef rota (navigation/gps_log.csv). Park hedefi değişince
  // sadece bu yeniden kurulur.
  _hedefRotaKur(hedef_rota) {
    if (this.hedefMesh) {
      this.yolGrubu.remove(this.hedefMesh);
      this.hedefMesh.geometry.dispose();
      this.hedefMesh = null;
    }
    this.hedefRota = hedef_rota.map(([la, lo]) => this.izdus(la, lo));
    this.hedefKumulatif = [0];
    for (let i = 1; i < this.hedefRota.length; i++) {
      const a = this.hedefRota[i - 1], b = this.hedefRota[i];
      this.hedefKumulatif.push(this.hedefKumulatif[i - 1] + Math.hypot(b.x - a.x, b.z - a.z));
    }
    if (this.hedefRota.length > 1) {
      const mat = new THREE.MeshBasicMaterial({ color: this.palet.hedef, transparent: true, opacity: 0.55, depthWrite: false, side: THREE.DoubleSide });
      mat.userData.renk = 'hedef';
      const m = new THREE.Mesh(seritGeo([this.hedefRota], 0.55, 0.05), mat);
      m.renderOrder = 1;
      this.hedefMesh = m;
      this.yolGrubu.add(m);
    }
  }

  rotaToplam() {
    return this.hedefKumulatif[this.hedefKumulatif.length - 1] || 0;
  }

  // Aracın hedef rotadaki yeri: {kalan, toplam, sapma}
  rotaIlerleme() {
    if (!this.konum || this.hedefRota.length < 2) return null;
    let enIyi = Infinity, enIyiI = 0;
    const p = this.konum;
    for (let i = 0; i < this.hedefRota.length; i++) {
      const q = this.hedefRota[i];
      const d = (q.x - p.x) ** 2 + (q.z - p.z) ** 2;
      if (d < enIyi) { enIyi = d; enIyiI = i; }
    }
    const toplam = this.rotaToplam();
    return { kalan: toplam - this.hedefKumulatif[enIyiI], toplam, sapma: Math.sqrt(enIyi) };
  }

  // ------------------------------------------------------------- araç
  _aracKur() {
    const grup = new THREE.Group();
    // Basit gövde: gerçek model (model/arac.obj) yüklenene kadar ya da yüklenemezse
    const basit = new THREE.Group();
    grup.add(basit);
    this.basitArac = basit;
    const boyaMat = new THREE.MeshStandardMaterial({ color: this.palet.arac, roughness: 0.35, metalness: 0.1 });
    boyaMat.userData.renk = 'arac';
    const camMat = new THREE.MeshStandardMaterial({ color: this.palet.cam, roughness: 0.15, metalness: 0.4 });
    camMat.userData.renk = 'cam';
    const lastikMat = new THREE.MeshStandardMaterial({ color: 0x111316, roughness: 0.9 });
    const stopMat = new THREE.MeshBasicMaterial({ color: 0xff3b30 });

    // Yan profil: +x ön. Gövde (bel çizgisine kadar)
    const L = ARAC_BOY / 2;
    const govde = new THREE.Shape([
      [L, 0.24], [L + 0.02, 0.5], [L - 0.2, 0.68], [-L + 0.1, 0.74], [-L, 0.66], [-L, 0.24],
    ].map(([x, y]) => new THREE.Vector2(x, y)));
    const govdeGeo = new THREE.ExtrudeGeometry(govde, {
      depth: ARAC_GENISLIK - 0.12, bevelEnabled: true, bevelThickness: 0.06, bevelSize: 0.06, bevelSegments: 3, curveSegments: 4,
    });
    govdeGeo.translate(0, 0, -(ARAC_GENISLIK - 0.12) / 2);
    govdeGeo.rotateY(Math.PI / 2);
    basit.add(new THREE.Mesh(govdeGeo, boyaMat));

    // Kabin: cam tavan
    const kabin = new THREE.Shape([
      [0.72, 0.72], [0.22, 1.16], [-0.72, 1.17], [-1.08, 0.74],
    ].map(([x, y]) => new THREE.Vector2(x, y)));
    const kabinGeo = new THREE.ExtrudeGeometry(kabin, {
      depth: ARAC_GENISLIK - 0.3, bevelEnabled: true, bevelThickness: 0.04, bevelSize: 0.04, bevelSegments: 2,
    });
    kabinGeo.translate(0, 0, -(ARAC_GENISLIK - 0.3) / 2);
    kabinGeo.rotateY(Math.PI / 2);
    basit.add(new THREE.Mesh(kabinGeo, camMat));

    // Tekerlekler
    const tekerGeo = new THREE.CylinderGeometry(0.27, 0.27, 0.2, 24);
    tekerGeo.rotateZ(Math.PI / 2);
    for (const [x, z] of [[-0.56, -0.82], [0.56, -0.82], [-0.56, 0.86], [0.56, 0.86]]) {
      const t = new THREE.Mesh(tekerGeo, lastikMat);
      t.position.set(x, 0.27, z);
      basit.add(t);
    }

    // Arka stop şeridi
    const stop = new THREE.Mesh(new THREE.BoxGeometry(ARAC_GENISLIK - 0.1, 0.04, 0.02), stopMat);
    stop.position.set(0, 0.6, L + 0.07);
    basit.add(stop);

    // Yumuşak gölge
    const g = document.createElement('canvas');
    g.width = g.height = 128;
    const c = g.getContext('2d');
    const grd = c.createRadialGradient(64, 64, 8, 64, 64, 64);
    grd.addColorStop(0, 'rgba(0,0,0,.55)');
    grd.addColorStop(1, 'rgba(0,0,0,0)');
    c.fillStyle = grd;
    c.fillRect(0, 0, 128, 128);
    const golge = new THREE.Mesh(
      new THREE.PlaneGeometry(ARAC_GENISLIK * 2.1, ARAC_BOY * 1.6),
      new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(g), transparent: true, depthWrite: false }),
    );
    golge.rotation.x = -Math.PI / 2;
    golge.position.y = 0.02;
    grup.add(golge);

    // Haritada da görünsün diye üstten konum halkası
    const halka = new THREE.Mesh(
      new THREE.RingGeometry(2.6, 3.4, 48),
      new THREE.MeshBasicMaterial({ color: 0x3d7bff, transparent: true, opacity: 0.35, depthWrite: false }),
    );
    halka.rotation.x = -Math.PI / 2;
    halka.position.y = 0.04;
    halka.userData.vurgu = true;
    grup.add(halka);
    this.halka = halka;

    grup.visible = false;
    this.arac = grup;
    this.sahne.add(grup);
  }

  /**
   * Aracın gerçek 3D modelini (Wavefront OBJ, cm biriminde) yükler.
   * Uzun eksen X olarak beklenir; ön yön OGACA_MODEL_ON ile seçilir.
   */
  async aracModeliYukle(url) {
    try {
      const yanit = await fetch(url);
      if (!yanit.ok) throw new Error(`${yanit.status}`);
      const model = objModeli(await yanit.text());
      this.arac.add(model);
      this.basitArac.visible = false;
      this.aracModeli = model;
      return true;
    } catch (e) {
      console.warn('Araç modeli yüklenemedi, basit gövde kullanılıyor:', e);
      return false;
    }
  }

  _izKur() {
    this.izGeo = new THREE.BufferGeometry();
    this.izGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * 2000), 3));
    this.izGeo.setDrawRange(0, 0);
    this.izMat = new THREE.LineBasicMaterial({ color: this.palet.iz, transparent: true, opacity: 0.8 });
    this.sahne.add(new THREE.Line(this.izGeo, this.izMat));
    // Her GPS ölçümü ayrıca nokta olarak (haritada GPS sıçramaları görünsün)
    this.sahne.add(new THREE.Points(this.izGeo, new THREE.PointsMaterial({
      color: 0x7dd3fc, size: 4, sizeAttenuation: false, transparent: true, opacity: 0.9, depthWrite: false,
    })));

    // LiDAR bulutu: araç çerçevesinde, aracın etrafında
    const EN_COK = 4000;
    this.lidarGeo = new THREE.BufferGeometry();
    this.lidarGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * EN_COK), 3));
    this.lidarGeo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(3 * EN_COK), 3));
    this.lidarGeo.setDrawRange(0, 0);
    this.lidarNoktalari = new THREE.Points(this.lidarGeo, new THREE.PointsMaterial({
      size: 0.12, vertexColors: true, transparent: true, opacity: 0.95, depthWrite: false,
    }));
    this.lidarNoktalari.frustumCulled = false;
    this.arac.add(this.lidarNoktalari);

    // Nav2'nin engel olarak gördüğü noktalar (2D, yerde): kırmızı, daha büyük
    this.engelGeo = new THREE.BufferGeometry();
    this.engelGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * 1500), 3));
    this.engelGeo.setDrawRange(0, 0);
    this.engelNoktalari = new THREE.Points(this.engelGeo, new THREE.PointsMaterial({
      size: 0.28, color: 0xef4444, transparent: true, opacity: 0.95, depthWrite: false,
    }));
    this.engelNoktalari.frustumCulled = false;
    this.engelNoktalari.renderOrder = 3;
    this.arac.add(this.engelNoktalari);
  }

  /** Nav2'nin engel olarak algıladığı noktalar [[x ileri, y sol], ...] (2D). */
  engelGoster(noktalar) {
    const n = Math.min(noktalar?.length || 0, 1500);
    const p = this.engelGeo.attributes.position.array;
    for (let i = 0; i < n; i++) {
      const [x, y] = noktalar[i];
      p[i * 3] = -y; p[i * 3 + 1] = 0.09; p[i * 3 + 2] = -x;
    }
    this.engelGeo.setDrawRange(0, n);
    this.engelGeo.attributes.position.needsUpdate = true;
  }

  /**
   * LiDAR noktaları [[x ileri, y sol, z], ...] (m, LiDAR yüksekliğine göre).
   * Yere yakınlar gri, gövde yüksekliğindekiler turuncu, yüksekler kırmızı.
   */
  lidarGoster(noktalar) {
    const n = Math.min(noktalar?.length || 0, 4000);
    const p = this.lidarGeo.attributes.position.array;
    const c = this.lidarGeo.attributes.color.array;
    for (let i = 0; i < n; i++) {
      const [x, y, z] = noktalar[i];
      // 2D: tüm noktalar yere yassıtılır (üstten bakış düzlemi); yükseklik yalnız tonla gösterilir
      const yer = z + LIDAR_YUKSEKLIK;          // zeminden yükseklik
      p[i * 3] = -y;
      p[i * 3 + 1] = 0.05;
      p[i * 3 + 2] = -x;
      const renk = yer < 0.15 ? [0.45, 0.5, 0.56] : [0.35, 0.78, 0.92];
      c[i * 3] = renk[0]; c[i * 3 + 1] = renk[1]; c[i * 3 + 2] = renk[2];
    }
    this.lidarGeo.setDrawRange(0, n);
    this.lidarGeo.attributes.position.needsUpdate = true;
    this.lidarGeo.attributes.color.needsUpdate = true;
  }

  /** ZED durma çizgisi: aracın önünden ZED_DURMA_M ileride, araç çerçevesinde enine çizgi + etiket. */
  _zedCizgiKur() {
    const on = ARAC_BOY / 2 + ZED_DURMA_M;
    const geo = new THREE.PlaneGeometry(ARAC_GENISLIK + 0.5, 0.14);
    geo.rotateX(-Math.PI / 2);
    geo.translate(0, 0.1, -on);
    this.zedCizgiMat = new THREE.MeshBasicMaterial({ color: 0x8a919b, transparent: true, opacity: 0.9, depthWrite: false, side: THREE.DoubleSide });
    this.zedCizgi = new THREE.Mesh(geo, this.zedCizgiMat);
    this.zedCizgi.renderOrder = 4;
    this.zedCizgi.visible = false;
    this.arac.add(this.zedCizgi);
    // Araç önünden çizgiye kadar soluk alan (ZED'in baktığı durma bölgesi)
    const alanGeo = new THREE.PlaneGeometry(ARAC_GENISLIK + 0.5, ZED_DURMA_M);
    alanGeo.rotateX(-Math.PI / 2);
    alanGeo.translate(0, 0.04, -(ARAC_BOY / 2 + ZED_DURMA_M / 2));
    this.zedAlanMat = new THREE.MeshBasicMaterial({ color: 0x8a919b, transparent: true, opacity: 0.0, depthWrite: false });
    this.zedAlan = new THREE.Mesh(alanGeo, this.zedAlanMat);
    this.zedAlan.visible = false;
    this.arac.add(this.zedAlan);
    this.zedEtiket = null;
    this.zedEtiketAnahtar = null;
  }

  /**
   * ZED durma çizgisi durumu. z = { calisiyor, engel: true|false|null }, kapali = sürüş ZED'i dikkate almıyor.
   * Engel var: kırmızı · engel yok: yeşil · kamera kare vermiyor: gri · gözlemci kapalı: gizli.
   */
  zedDurumu(z, kapali) {
    const gorunur = !!z?.calisiyor;
    this.zedCizgi.visible = gorunur;
    this.zedAlan.visible = gorunur;
    let metin = null, renk = null;
    if (gorunur) {
      const esik = z.esik_m ?? ZED_DURMA_M;
      if (z.engel === true) { renk = this.renkTehlike; metin = `ZED DUR · ${esik} m`; }
      else if (z.engel === false) { renk = this.renkIyi; metin = `ZED ${esik} m`; }
      else { renk = new THREE.Color(0x8a919b); metin = 'ZED kamera yok'; }
      if (kapali && z.engel != null) metin += ' (sürüşte kapalı)';
      this.zedCizgiMat.color.copy(renk);
      this.zedCizgiMat.opacity = kapali ? 0.55 : 0.95;
      this.zedAlanMat.color.copy(renk);
      this.zedAlanMat.opacity = z.engel === true ? 0.28 : z.engel === false ? 0.1 : 0.0;
    }
    const anahtar = metin ? `${metin}|${renk.getHexString()}` : null;
    if (anahtar === this.zedEtiketAnahtar) return;
    this.zedEtiketAnahtar = anahtar;
    if (this.zedEtiket) { this.arac.remove(this.zedEtiket); this.zedEtiket = null; }
    if (!metin) return;
    this.zedEtiket = etiketSprite(metin, `#${renk.getHexString()}`);
    this.zedEtiket.position.set(ARAC_GENISLIK / 2 + 0.4, 0.15, -(ARAC_BOY / 2 + ZED_DURMA_M));
    this.zedEtiket.renderOrder = 5;
    this.arac.add(this.zedEtiket);
  }

  _koridorKur() {
    const geo = new THREE.PlaneGeometry(ARAC_GENISLIK, GUVENLIK_UFKU_M);
    geo.rotateX(-Math.PI / 2);
    geo.translate(0, 0.035, -(ARAC_BOY / 2 + GUVENLIK_UFKU_M / 2));
    this.koridorMat = new THREE.MeshBasicMaterial({ color: 0x35c46a, transparent: true, opacity: 0.0, depthWrite: false });
    this.koridor = new THREE.Mesh(geo, this.koridorMat);
    this.arac.add(this.koridor);
  }

  // ------------------------------------------------------------- tema
  temaUygula() {
    const kok = document.documentElement;
    let tema = kok.dataset.tema;
    if (tema !== 'acik' && tema !== 'koyu') {
      tema = window.matchMedia('(prefers-color-scheme: light)').matches ? 'acik' : 'koyu';
    }
    this.temaAdi = tema;
    this.palet = PALET[tema];
    this.renkPanel = new THREE.Color(cssRenk('--panel'));
    this.renkZemin = new THREE.Color(cssRenk('--zemin'));
    this.renkVurgu = new THREE.Color(cssRenk('--vurgu'));
    this.renkUyari = new THREE.Color(cssRenk('--uyari'));
    this.renkIyi = new THREE.Color(cssRenk('--iyi'));
    this.renkTehlike = new THREE.Color(cssRenk('--tehlike'));
    this.takipSis.color.copy(this.renkPanel);

    this.hemi.color.setHex(this.palet.hemiUst);
    this.hemi.groundColor.setHex(this.palet.hemiAlt);
    this.hemi.intensity = this.palet.hemi;
    this.gunes.intensity = this.palet.gunes;

    this.sahne.traverse((o) => {
      const mats = Array.isArray(o.material) ? o.material : (o.material ? [o.material] : []);
      for (const m of mats) {
        const k = m.userData?.renk;
        if (k && this.palet[k] !== undefined) m.color.setHex(this.palet[k]);
      }
      if (o.userData?.vurgu) o.material.color.copy(this.renkVurgu);
    });
    if (this.nav2Mesh.stable) this.nav2Mesh.stable.material.color.copy(this.renkVurgu);
    if (this.nav2Mesh.escape) this.nav2Mesh.escape.material.color.copy(this.renkUyari);
  }

  // ------------------------------------------------------------- harita kamerası
  _haritaVarsayilan() {
    const s = this.sinir;
    const merkez = this.gorunen ?? { x: (s.minX + s.maxX) / 2, z: (s.minZ + s.maxZ) / 2 };
    const mesafe = this.takipModu && this.gorunen ? 70 : s.kosegen * 1.05;
    this.kontrol?.target.set(merkez.x, 0, merkez.z);
    const polar = this.uc ? 0.82 : 0.001;
    this.haritaKamera.position.set(
      merkez.x,
      Math.cos(polar) * mesafe,
      merkez.z + Math.sin(polar) * mesafe,
    );
    this.haritaKamera.lookAt(merkez.x, 0, merkez.z);
    this.kontrol?.update();
  }

  boyutAyarla(uc) {
    this.uc = uc;
    this.kontrol.minPolarAngle = 0;
    this.kontrol.maxPolarAngle = uc ? 1.25 : 0.001;
    const hedef = this.kontrol.target;
    const ofs = this.haritaKamera.position.clone().sub(hedef);
    const mesafe = ofs.length();
    const azimut = Math.atan2(ofs.x, ofs.z);
    const polar = uc ? 0.82 : 0.001;
    this.haritaKamera.position.set(
      hedef.x + Math.sin(polar) * Math.sin(azimut) * mesafe,
      hedef.y + Math.cos(polar) * mesafe,
      hedef.z + Math.sin(polar) * Math.cos(azimut) * mesafe,
    );
    this.kontrol.update();
  }

  ortala() {
    this.takipModu = true;
    this.onTakipDegisti?.(true);
    this._haritaVarsayilan();
  }

  /** Aracın ekranda durduğu yer (canlı konum ya da park yeri), lat/lon. */
  aracKonumu() {
    const p = this.konum ?? this.gorunen ?? this._parkKonumu();
    return this.geriIzdus(p.x, p.z);
  }

  /** Haritayı bir noktaya kaydırır (takip modu kapanır). */
  konumaOdakla(lat, lon) {
    const p = this.izdus(lat, lon);
    const hedef = this.kontrol.target;
    const dx = p.x - hedef.x, dz = p.z - hedef.z;
    hedef.x += dx; hedef.z += dz;
    this.haritaKamera.position.x += dx;
    this.haritaKamera.position.z += dz;
    this.takipModu = false;
    this.onTakipDegisti?.(false);
    this.kontrol.update();
  }

  yakinlastir(oran) {
    const hedef = this.kontrol.target;
    const ofs = this.haritaKamera.position.clone().sub(hedef).multiplyScalar(oran);
    const d = THREE.MathUtils.clamp(ofs.length(), this.kontrol.minDistance, this.kontrol.maxDistance);
    ofs.setLength(d);
    this.haritaKamera.position.copy(hedef).add(ofs);
    this.kontrol.update();
  }

  // ------------------------------------------------------------- telemetri
  telemetri(t) {
    if (t && t.lat != null && t.lon != null) {
      const p = this.izdus(t.lat, t.lon);
      this.konum = p;
      if (!this._gercekKonumVar) {
        this._gercekKonumVar = true;
        this.gorunen = { ...p };
        if (this.takipModu) this._haritaVarsayilan();
      }
      const yonDeg = t.yon ?? t.cog;
      if (yonDeg != null) { this.yon = yonDeg * Math.PI / 180; this._yonVar = true; }
      const son = this.iz[this.iz.length - 1];
      if (!son || Math.hypot(son.x - p.x, son.z - p.z) > 0.4) {
        this.iz.push(p);
        if (this.iz.length > 2000) this.iz.shift();
        const dizi = this.izGeo.attributes.position.array;
        this.iz.forEach((q, i) => { dizi[i * 3] = q.x; dizi[i * 3 + 1] = 0.06; dizi[i * 3 + 2] = q.z; });
        this.izGeo.attributes.position.needsUpdate = true;
        this.izGeo.setDrawRange(0, this.iz.length);
      }
    } else {
      this.konum = null;
    }
    this.kacinma = t?.kacinma ?? null;
    this.lidarGoster(this.konum ? t?.lidar : null);
    this.engelGoster(this.konum ? t?.engel : null);
    this._nav2Yol('stable', t?.stable_gps, t?.stable_gps_id, 0.9, 0.07);
    this._nav2Yol('escape', t?.escape_gps, t?.escape_gps_id, 0.9, 0.08);
  }

  _nav2PaySil(ad) {
    const m = this.nav2Pay[ad];
    if (!m) return;
    this.yolGrubu.remove(m);
    m.geometry.dispose();
    this.nav2Pay[ad] = null;
  }

  _nav2Yol(ad, noktalar, kimlik, genislik, y) {
    if (kimlik === this.nav2Kimlik[ad]) return;
    this.nav2Kimlik[ad] = kimlik;
    if (this.nav2Mesh[ad]) {
      this.yolGrubu.remove(this.nav2Mesh[ad]);
      this.nav2Mesh[ad].geometry.dispose();
      this.nav2Mesh[ad] = null;
    }
    this._nav2PaySil(ad);
    if (!noktalar || noktalar.length < 2) return;
    const p = noktalar.map(([la, lo]) => this.izdus(la, lo));
    // Pay çizgisi: yolun iki yanında aracın Nav2'deki dış sınırı (footprint + padding), kırmızı
    const pay = new THREE.Mesh(
      seritGeo([kaydir(p, NAV2_PAY_YARI_M), kaydir(p, -NAV2_PAY_YARI_M)], 0.09, y + 0.005),
      new THREE.MeshBasicMaterial({ color: NAV2_PAY_RENK, transparent: true, opacity: 0.95, depthWrite: false, side: THREE.DoubleSide }));
    pay.renderOrder = 2;
    this.nav2Pay[ad] = pay;
    this.yolGrubu.add(pay);
    const renk = ad === 'stable' ? this.renkVurgu : this.renkUyari;
    const m = new THREE.Mesh(seritGeo([p], genislik, y),
      new THREE.MeshBasicMaterial({ color: renk, transparent: true, opacity: 0.95, depthWrite: false, side: THREE.DoubleSide }));
    m.renderOrder = 2;
    this.nav2Mesh[ad] = m;
    this.yolGrubu.add(m);
  }

  // ------------------------------------------------------------- çizim
  ciz(alanlar, dt) {
    const { arac: aracR, takip, harita } = alanlar;
    const w = window.innerWidth, h = window.innerHeight;
    const r = this.renderer;
    if (this._boyut?.w !== w || this._boyut?.h !== h) {
      r.setSize(w, h, false);
      this._boyut = { w, h };
    }
    this.haritaAlani = harita;

    // Yumuşatma
    // Araç her zaman çizilir: konum yoksa hedef rotanın başında park hâlinde
    const k = 1 - Math.exp(-dt * 6);
    const canli = !!this.konum;
    const park = canli ? null : this._parkKonumu();
    const hedefP = canli ? this.konum : park;
    // Yön bilgisi (LIO-SAM/COG) yoksa araç sabit kuzeye değil rota yönüne bakar
    const hedefYon = canli && this._yonVar ? this.yon : (park || this._parkKonumu()).yon;
    if (!this.gorunen) {
      this.gorunen = { x: hedefP.x, z: hedefP.z };
      this.gorunenYon = hedefYon;
    }
    if (Math.hypot(hedefP.x - this.gorunen.x, hedefP.z - this.gorunen.z) > 30) {
      this.gorunen = { x: hedefP.x, z: hedefP.z };
      this.gorunenYon = hedefYon;
    }
    this.gorunen.x += (hedefP.x - this.gorunen.x) * k;
    this.gorunen.z += (hedefP.z - this.gorunen.z) * k;
    this.gorunenYon += aciFarki(this.gorunenYon, hedefYon) * k;
    const gorunur = true;
    this.arac.visible = true;
    this.arac.position.set(this.gorunen.x, 0, this.gorunen.z);
    this.arac.rotation.y = -this.gorunenYon;
    const durum = canli ? this.kacinma : null;
    const renk = durum === 'BLOCKED' || durum === 'STOPPING' ? this.renkTehlike
      : durum === 'NAVIGATING' || durum === 'PLANNING' ? this.renkUyari : this.renkIyi;
    this.koridorMat.color.copy(renk);
    this.koridorMat.opacity = durum ? 0.32 : 0.0;
    this.halka.scale.setScalar(1 + 0.08 * Math.sin(performance.now() / 400));
    this._canli = canli;

    // Takip modunda harita aracı izler
    if (this.takipModu && gorunur) {
      const hedef = this.kontrol.target;
      const dx = this.gorunen.x - hedef.x, dz = this.gorunen.z - hedef.z;
      hedef.x += dx; hedef.z += dz;
      this.haritaKamera.position.x += dx;
      this.haritaKamera.position.z += dz;
    }
    this.kontrol.update();

    // Tüm tuvali panel rengiyle temizle (araç sütununun yazı alanları)
    r.setScissor(0, 0, w, h);
    r.setViewport(0, 0, w, h);
    r.setClearColor(this.renkPanel, 1);
    r.clear();

    // --- Harita
    if (harita.width > 0 && harita.height > 0) {
      this._gorunum(harita, h);
      r.setClearColor(this.renkZemin, 1);
      r.clear();
      this.haritaKamera.aspect = harita.width / harita.height;
      this.haritaKamera.updateProjectionMatrix();
      this.sahne.fog = null;
      this.halka.visible = this._canli;
      for (const k of this.planGrubu.children) k.visible = true;
      r.render(this.sahne, this.haritaKamera);
    }

    // --- Takip kamerası
    if (takip.width > 0 && takip.height > 0) {
      this._gorunum(takip, h);
      r.setClearColor(this.renkPanel, 1);
      r.clear();
      const merkez = this.gorunen;
      const a = this.gorunenYon;
      const ileri = { x: Math.sin(a), z: -Math.cos(a) };
      const geri = 6.2, yuk = 3.3;
      this.takipKamera.position.set(merkez.x - ileri.x * geri, yuk, merkez.z - ileri.z * geri);
      this.takipKamera.lookAt(merkez.x + ileri.x * 5.5, 0.3, merkez.z + ileri.z * 5.5);
      this.takipKamera.aspect = takip.width / takip.height;
      this.takipKamera.updateProjectionMatrix();
      this.sahne.fog = this.takipSis;
      this.halka.visible = false;
      for (const k of this.planGrubu.children) if (k.userData.sadeceHarita) k.visible = false;
      r.render(this.sahne, this.takipKamera);
    }
  }

  _gorunum(alan, h) {
    const y = h - alan.bottom;
    this.renderer.setScissor(alan.left, y, alan.width, alan.height);
    this.renderer.setViewport(alan.left, y, alan.width, alan.height);
  }
}

// ------------------------------------------------------------------ araç modeli

// Modelin ön ucu +X yönündeyse 1, -X yönündeyse -1
const OGACA_MODEL_ON = 1;
// CAD dosyası Z-yukarı dışa aktarılmış: (x, y, z) → (x, z, -y) ile Y-yukarıya çevrilir.
// Model ters görünürse -1 yapın.
const OGACA_MODEL_Z_YUKARI = 1;

// CAD malzeme adlarından renk (OBJ ile .mtl gelmediği için)
function malzemeRengi(ad) {
  const a = ad.toLocaleLowerCase('tr');
  const renk = (hex, ek = {}) => ({ color: hex, roughness: 0.5, metalness: 0.1, ...ek });
  if (a.includes('mavi')) return renk(0x2459c8, { roughness: 0.35 });
  if (a.includes('yeşil')) return renk(0x2f9e55);
  if (a.includes('siyah')) return renk(0x1b1d20, { roughness: 0.6 });
  if (a.includes('sarı')) return renk(0xf2c230);
  if (a.includes('kırmızı')) return renk(0xd8322d);
  if (a.includes('saydam')) return renk(0x9aa3ad, { transparent: true, opacity: 0.45, roughness: 0.2, depthWrite: false });
  if (a.includes('kumaş')) return renk(0xc9b08a, { roughness: 0.9 });
  if (a.includes('çelik') || a.includes('demir')) return renk(0xb8bec6, { metalness: 0.75, roughness: 0.35 });
  const m = a.match(/opaque\((\d+),(\d+),(\d+)\)/);
  if (m) return renk((Number(m[1]) << 16) | (Number(m[2]) << 8) | Number(m[3]));
  return renk(0xd9dde2);
}

// Küçük OBJ okuyucu: v / vn / f (çokgenleri yelpaze ile üçgenler), usemtl'e göre gruplar
function objModeli(metin) {
  const v = [], vn = [];
  const gruplar = new Map();
  let aktif = 'varsayilan';
  const grup = (ad) => {
    if (!gruplar.has(ad)) gruplar.set(ad, { p: [], n: [] });
    return gruplar.get(ad);
  };
  let g = grup(aktif);
  const satirlar = metin.split('\n');
  for (let i = 0; i < satirlar.length; i++) {
    const satir = satirlar[i];
    const c0 = satir.charCodeAt(0), c1 = satir.charCodeAt(1);
    if (c0 === 118 && c1 === 32) {                // "v "
      const a = satir.trim().split(/\s+/);
      v.push(+a[1], OGACA_MODEL_Z_YUKARI * +a[3], -OGACA_MODEL_Z_YUKARI * +a[2]);
    } else if (c0 === 118 && c1 === 110) {        // "vn"
      const a = satir.trim().split(/\s+/);
      vn.push(+a[1], OGACA_MODEL_Z_YUKARI * +a[3], -OGACA_MODEL_Z_YUKARI * +a[2]);
    } else if (c0 === 102 && c1 === 32) {         // "f "
      const a = satir.trim().split(/\s+/).slice(1).map((t) => {
        const [pi, , ni] = t.split('/');
        const pIdx = Number(pi), nIdx = ni ? Number(ni) : 0;
        return [pIdx < 0 ? v.length / 3 + pIdx : pIdx - 1, nIdx < 0 ? vn.length / 3 + nIdx : nIdx - 1];
      });
      for (let k = 1; k + 1 < a.length; k++) {
        for (const [pi, ni] of [a[0], a[k], a[k + 1]]) {
          g.p.push(v[pi * 3], v[pi * 3 + 1], v[pi * 3 + 2]);
          if (ni >= 0) g.n.push(vn[ni * 3], vn[ni * 3 + 1], vn[ni * 3 + 2]);
        }
      }
    } else if (satir.startsWith('usemtl ')) {
      aktif = satir.slice(7).trim();
      g = grup(aktif);
    }
  }

  // Sınırlar (cm), merkezleme ve ölçek
  let min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < v.length; i += 3) {
    for (let k = 0; k < 3; k++) {
      if (v[i + k] < min[k]) min[k] = v[i + k];
      if (v[i + k] > max[k]) max[k] = v[i + k];
    }
  }
  const merkezX = (min[0] + max[0]) / 2, merkezZ = (min[2] + max[2]) / 2;

  const model = new THREE.Group();
  for (const [ad, veri] of gruplar) {
    if (!veri.p.length) continue;
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(veri.p, 3));
    if (veri.n.length === veri.p.length) geo.setAttribute('normal', new THREE.Float32BufferAttribute(veri.n, 3));
    else geo.computeVertexNormals();
    const mat = new THREE.MeshStandardMaterial({ ...malzemeRengi(ad), side: THREE.DoubleSide });
    model.add(new THREE.Mesh(geo, mat));
  }
  // cm → m; tabanı zemine oturt; uzun ekseni (X) araç ileri eksenine (-Z) çevir
  const ic = new THREE.Group();
  ic.add(model);
  model.position.set(-merkezX, -min[1], -merkezZ);
  ic.scale.setScalar(0.01);
  ic.rotation.y = OGACA_MODEL_ON > 0 ? Math.PI / 2 : -Math.PI / 2;
  const dis = new THREE.Group();
  dis.add(ic);
  dis.userData.boyut = { boy: (max[0] - min[0]) / 100, genislik: (max[2] - min[2]) / 100, yukseklik: (max[1] - min[1]) / 100 };
  // Modelde tekerlek yok; çamurlukların içine lastik eklenir (çamurluk merkezleri ~boyun ±%33ü)
  const { boy, genislik } = dis.userData.boyut;
  const lastikGeo = new THREE.CylinderGeometry(0.27, 0.27, 0.18, 28);
  lastikGeo.rotateZ(Math.PI / 2);
  const lastikMat = new THREE.MeshStandardMaterial({ color: 0x15171a, roughness: 0.85 });
  const jantMat = new THREE.MeshStandardMaterial({ color: 0x9aa1a9, metalness: 0.6, roughness: 0.4 });
  const jantGeo = new THREE.CylinderGeometry(0.13, 0.13, 0.19, 20);
  jantGeo.rotateZ(Math.PI / 2);
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const x = sx * (genislik / 2 - 0.14), z = sz * boy * 0.33;
      const lastik = new THREE.Mesh(lastikGeo, lastikMat);
      lastik.position.set(x, 0.27, z);
      const jant = new THREE.Mesh(jantGeo, jantMat);
      jant.position.set(x, 0.27, z);
      dis.add(lastik, jant);
    }
  }
  return dis;
}

// Haritada okunaklı kalan, ekranda sabit boyutlu etiket (pin).
const etiketOnbellek = new Map();   // "renk|metin" -> ortak SpriteMaterial (yok edilmez)

function etiketSprite(metin, renk) {
  const anahtar = `${renk}|${metin}`;
  const var_ = etiketOnbellek.get(anahtar);
  if (var_) {
    const sprite = new THREE.Sprite(var_.malzeme);
    sprite.scale.copy(var_.olcek);
    sprite.center.set(0.5, 0);
    return sprite;
  }
  const olcek = 2;
  const c = document.createElement('canvas');
  const ctx = c.getContext('2d');
  ctx.font = `700 ${13 * olcek}px system-ui, sans-serif`;
  const w = Math.max(26 * olcek, ctx.measureText(metin).width + 18 * olcek);
  const h = 26 * olcek;
  c.width = w;
  c.height = h + 8 * olcek;
  ctx.font = `700 ${13 * olcek}px system-ui, sans-serif`;
  ctx.fillStyle = renk;
  ctx.beginPath();
  ctx.roundRect(0, 0, w, h, h / 2);
  ctx.fill();
  ctx.beginPath();
  ctx.moveTo(w / 2 - 6 * olcek, h - 1);
  ctx.lineTo(w / 2, h + 7 * olcek);
  ctx.lineTo(w / 2 + 6 * olcek, h - 1);
  ctx.fill();
  ctx.fillStyle = '#ffffff';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(metin, w / 2, h / 2 + olcek);
  const doku = new THREE.CanvasTexture(c);
  doku.colorSpace = THREE.SRGBColorSpace;
  const malzeme = new THREE.SpriteMaterial({
    map: doku, depthTest: false, sizeAttenuation: false, transparent: true,
  });
  malzeme.userData.ortak = true;
  const sprite = new THREE.Sprite(malzeme);
  const yukseklik = 0.045;
  sprite.scale.set(yukseklik * c.width / c.height, yukseklik, 1);
  sprite.center.set(0.5, 0);
  etiketOnbellek.set(anahtar, { malzeme, olcek: sprite.scale.clone() });
  return sprite;
}

// Duba OBJ'si (Z yukarı, metre) -> three.js geometrisi (Y yukarı). Araç modelindeki dönüşümün aynısı.
function bariyerGeometri(metin) {
  const v = [], vn = [], p = [], n = [];
  for (const satir of metin.split('\n')) {
    if (satir.startsWith('v ')) {
      const a = satir.trim().split(/\s+/);
      v.push(+a[1], +a[3], -a[2]);
    } else if (satir.startsWith('vn ')) {
      const a = satir.trim().split(/\s+/);
      vn.push(+a[1], +a[3], -a[2]);
    } else if (satir.startsWith('f ')) {
      const a = satir.trim().split(/\s+/).slice(1).map((t) => {
        const [pi, , ni] = t.split('/');
        return [Number(pi) - 1, ni ? Number(ni) - 1 : -1];
      });
      for (let k = 1; k + 1 < a.length; k++) {
        for (const [pi, ni] of [a[0], a[k], a[k + 1]]) {
          p.push(v[pi * 3], v[pi * 3 + 1], v[pi * 3 + 2]);
          if (ni >= 0) n.push(vn[ni * 3], vn[ni * 3 + 1], vn[ni * 3 + 2]);
        }
      }
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(p, 3));
  if (n.length === p.length) geo.setAttribute('normal', new THREE.Float32BufferAttribute(n, 3));
  else geo.computeVertexNormals();
  return geo;
}

// Çizgiyi soluna (ofset > 0) ya da sağına (ofset < 0) paralel kaydırır. Noktalar {x,z}; seritGeo ile aynı yön kuralı.
function kaydir(c, ofset) {
  return c.map((p, i) => {
    const a = c[Math.max(0, i - 1)], b = c[Math.min(c.length - 1, i + 1)];
    const l = Math.hypot(b.x - a.x, b.z - a.z) || 1;
    const dx = (b.x - a.x) / l, dz = (b.z - a.z) / l;
    return { x: p.x - dz * ofset, z: p.z + dx * ofset };
  });
}

// Çoklu çizgiden düz şerit (ribbon) geometrisi. Noktalar {x,z}.
function seritGeo(cizgiler, genislik, y) {
  const konumlar = [];
  const yari = genislik / 2;
  for (const c of cizgiler) {
    if (c.length < 2) continue;
    const sol = [], sag = [];
    for (let i = 0; i < c.length; i++) {
      const a = c[Math.max(0, i - 1)], b = c[Math.min(c.length - 1, i + 1)];
      let dx = b.x - a.x, dz = b.z - a.z;
      const l = Math.hypot(dx, dz) || 1;
      dx /= l; dz /= l;
      sol.push([c[i].x - dz * yari, c[i].z + dx * yari]);
      sag.push([c[i].x + dz * yari, c[i].z - dx * yari]);
    }
    for (let i = 0; i < c.length - 1; i++) {
      const a = c[i], b = c[i + 1];
      if (Math.hypot(b.x - a.x, b.z - a.z) > 6) continue; // rota içi atlamaları çizme
      const [l1, l2, r1, r2] = [sol[i], sol[i + 1], sag[i], sag[i + 1]];
      konumlar.push(l1[0], y, l1[1], r1[0], y, r1[1], l2[0], y, l2[1]);
      konumlar.push(l2[0], y, l2[1], r1[0], y, r1[1], r2[0], y, r2[1]);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(konumlar, 3));
  return geo;
}
