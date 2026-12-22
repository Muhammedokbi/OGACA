// OGACA araç ekranı: 3D sahne.
// Tek WebGL tuvali, iki görünüm: soldaki takip kamerası ve sağdaki parkur
// haritası. Aynı sahne iki kez, makas (scissor) ile ayrı alanlara çizilir.
//
// Ağır hesaplar Rust sunucuda yapılır (rust/crates/ogaca_ekran/src/sahne_veri.rs):
// araç/duba modelleri, parkur geometrisi (adalar, kenar şeritleri, hedef rota, duba
// matrisleri), LiDAR/engel noktaları ve rota ilerlemesi hazır ikili tampon olarak gelir.
// Bu dosya yalnız onları ekran kartına verir ve sahneyi YALNIZ bir şey değişince çizer.

import * as THREE from './vendor/three.module.js';
import { OrbitControls } from './vendor/OrbitControls.js';
import { tabelaCiz } from './tabelalar.js';
import { ikiliAl } from './ikili.js';

const M_DERECE_LAT = 111320;
const ARAC_GENISLIK = 1.22;     // guvenlik_kapisi half_width_m * 2
const ARAC_BOY = 2.6;
const GUVENLIK_UFKU_M = 2.0;    // guvenlik_kapisi horizon_m
// Nav2 pay çizgisi: footprint yarı genişliği (0.62) + global_costmap footprint_padding (0.20), nav2_params.yaml
const NAV2_PAY_YARI_M = 0.82;
const NAV2_PAY_RENK = 0xef4444;
// ZED durma çizgisi: zed_obstacle_observer bu mesafeden yakın engelde DUR yollar (mesafe<1.5m)
const ZED_DURMA_M = 1.5;
// LiDAR kaçınma çizgisi: auto_avoidance bu mesafede (öngörülen yol üstünde) engel görünce kaçış
// rotası arar (src/nav2_dry_run/config/auto_avoidance.yaml collision_horizon_m)
const LIDAR_KACINMA_M = 6.0;
const LIDAR_EN_COK = 4000;
const ENGEL_EN_COK = 1500;
// Yumuşatma bitti sayılan eşikler (bunların altında yeni kare istenmez)
const DURGUN_M = 0.003;
const DURGUN_RAD = 0.0005;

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

function geometri(konum, normal = null, indeks = null) {
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(konum, 3));
  if (normal && normal.length === konum.length) geo.setAttribute('normal', new THREE.BufferAttribute(normal, 3));
  if (indeks) geo.setIndex(new THREE.BufferAttribute(indeks, 1));
  return geo;
}

function nesneyiSerbestBirak(kok) {
  kok.traverse((o) => {
    if (!o.userData?.ortakGeometri) o.geometry?.dispose();   // duba modeli haritalar arasında paylaşılır
    const mats = Array.isArray(o.material) ? o.material : (o.material ? [o.material] : []);
    for (const m of mats) {
      if (m.userData?.ortak) continue;   // ortak etiket malzemeleri korunur
      m.map?.dispose();
      m.dispose();
    }
  });
}

export class Sahne {
  /**
   * @param tuval WebGL tuvali
   * @param alanlar () => ({ takip: DOMRect, harita: DOMRect }) — yalnız çizim anında okunur
   */
  constructor(tuval, alanlar) {
    this.tuval = tuval;
    this._alanlar = alanlar;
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
    this.park = null;             // konum yokken aracın durduğu yer {x, z, yon} (sunucudan)
    this.rotaToplamM = 0;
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

    // İsteğe bağlı çizim: kare yalnız bir şey değişince istenir
    this._kareIstendi = false;
    this._oncekiZaman = null;
    this._kareFn = (t) => this._kare(t);
    this.kareSayisi = 0;          // ölçüm/hata ayıklama için

    this._aracKur();
    this._izKur();
    this._koridorKur();
    this.zedM = ZED_DURMA_M;
    this.ufukM = GUVENLIK_UFKU_M;
    this.kacinmaM = LIDAR_KACINMA_M;
    this._zedCizgiKur();
    this._lidarCizgiKur();

    // Harita kontrolü: sadece harita alanındaki olaylar OrbitControls'a gitsin
    this.haritaAlani = null;
    const filtre = (e) => {
      this.haritaAlani = this._alanlar().harita;   // panel açılıp kapanmışsa güncel alan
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
    this.kontrol.addEventListener('change', () => this.iste());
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
    window.addEventListener('resize', () => this.iste());

    this.temaUygula();
    this._haritaVarsayilan();
  }

  // ------------------------------------------------------------ isteğe bağlı çizim
  /** Bir sonraki ekran yenilemesinde bir kare çizilmesini ister (birden çok çağrı tek kareye iner). */
  iste() {
    if (this._kareIstendi) return;
    this._kareIstendi = true;
    requestAnimationFrame(this._kareFn);
  }

  _kare(simdi) {
    this._kareIstendi = false;
    // Uzun bir duraklamadan sonra ilk kare: yumuşatma tek karede sıçramasın
    const dt = this._oncekiZaman == null ? 1 / 60 : Math.min(0.1, (simdi - this._oncekiZaman) / 1000);
    this._oncekiZaman = simdi;
    const devam = this.ciz(this._alanlar(), dt);
    if (devam || this._kareIstendi) this.iste();
    else this._oncekiZaman = null;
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

  // Konum yokken aracın durduğu yer: hedef rotanın başı, rotaya bakar (sunucu hesaplar)
  _parkKonumu() {
    if (this.park) return this.park;
    const s = this.sinir;
    return { x: (s.minX + s.maxX) / 2, z: (s.minZ + s.maxZ) / 2, yon: 0 };
  }

  // ------------------------------------------------------------- katmanlar
  _katmanSil(ad) {
    const eski = this.katmanlar[ad];
    if (!eski) return;
    this.planGrubu.remove(eski);
    nesneyiSerbestBirak(eski);
    delete this.katmanlar[ad];
    this.iste();
  }

  _katmanEkle(ad, nesne) {
    this._katmanSil(ad);
    if (!nesne) return;
    this.katmanlar[ad] = nesne;
    this.planGrubu.add(nesne);
    this.iste();
  }

  /** A* için kayıtlı yol ağı (null: gizle). */
  yolAgiGoster(cizgiler) {
    if (!cizgiler) return this._katmanSil('ag');
    if (this.katmanlar.ag && this._agKaynak === cizgiler) return;   // aynı ağ: yeniden kurma
    this._agKaynak = cizgiler;
    const konumlar = [];
    for (const c of cizgiler) {
      for (let i = 0; i < c.length - 1; i++) {
        const a = this.izdus(c[i][0], c[i][1]), b = this.izdus(c[i + 1][0], c[i + 1][1]);
        if (Math.hypot(b.x - a.x, b.z - a.z) > 6) continue;
        konumlar.push(a.x, 0.07, a.z, b.x, 0.07, b.z);
      }
    }
    const cizgi = new THREE.LineSegments(geometri(new Float32Array(konumlar)), new THREE.LineBasicMaterial({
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
      nesneyiSerbestBirak(this.tabela3d);
      this.tabela3d = null;
    }
    this.iste();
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
  /**
   * Sunucunun hazırladığı parkur geometrisi (`/api/parkur-geo`, ikili).
   * sadeceRota: yalnız hedef rota şeridi, park yeri ve rota uzunluğu güncellenir
   * (geometri mevcut izdüşüm merkeziyle istenmiş olmalı).
   */
  parkurYukle({ meta, blok }, { sadeceRota = false } = {}) {
    this.park = meta.park;
    this.rotaToplamM = meta.toplam || 0;
    if (sadeceRota) {
      this._hedefRotaKur(blok('hedef'));
      this.iste();
      return;
    }
    // Yeni harita = yeni projeksiyon merkezi: iz ve Nav2 yolları yeniden kurulur
    this.iz = [];
    this.izGeo.setDrawRange(0, 0);
    this.gorunen = null;
    this._gercekKonumVar = false;
    this.nav2Kimlik = { stable: undefined, escape: undefined };
    this.merkez = { lat: meta.merkez[0], lon: meta.merkez[1] };
    this.kosLat = Math.cos(this.merkez.lat * Math.PI / 180);
    this.sinir = meta.sinir;
    this._agKaynak = null;

    for (const c of [...this.parkurGrubu.children]) {
      this.parkurGrubu.remove(c);
      nesneyiSerbestBirak(c);
    }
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

    // Kapalı adalar (yükseltilmiş refüj): üst kapak ve yan duvarlar sunucuda üçgenlenir
    const adaUst = blok('ada_ust'), adaYan = blok('ada_yan');
    if (adaUst?.length) {
      const ust = new THREE.MeshStandardMaterial({ color: this.palet.ada, roughness: .95 });
      ust.userData.renk = 'ada';
      this.parkurGrubu.add(new THREE.Mesh(geometri(adaUst, blok('ada_ust_normal')), ust));
    }
    if (adaYan?.length) {
      const yan = new THREE.MeshStandardMaterial({ color: this.palet.adaYan, roughness: .95 });
      yan.userData.renk = 'adaYan';
      this.parkurGrubu.add(new THREE.Mesh(geometri(adaYan, blok('ada_yan_normal')), yan));
    }

    const cizgi = blok('cizgi');
    if (cizgi?.length) {
      const cizgiMat = new THREE.MeshBasicMaterial({ color: this.palet.cizgi, side: THREE.DoubleSide });
      cizgiMat.userData.renk = 'cizgi';
      this.parkurGrubu.add(new THREE.Mesh(geometri(cizgi), cizgiMat));
    }

    for (const ad of ['stable', 'escape']) {
      if (this.nav2Mesh[ad]) {
        this.yolGrubu.remove(this.nav2Mesh[ad]);
        nesneyiSerbestBirak(this.nav2Mesh[ad]);
        this.nav2Mesh[ad] = null;
      }
      this._nav2PaySil(ad);
    }
    this._hedefRotaKur(blok('hedef'));
    this._haritaVarsayilan();
    this.bariyerlerGoster(blok('duba_0'), blok('duba_1'));
    this.iste();
  }

  /**
   * Pist sınırındaki dubalar. Model ve örnek matrisleri sunucudan (Gazebo'daki ile aynı OBJ).
   * kirmizi/beyaz: 16'şar sayılık sütun öncelikli dönüşüm matrisleri.
   */
  async bariyerlerGoster(kirmizi, beyaz) {
    const sira = (this._bariyerSirasi = (this._bariyerSirasi || 0) + 1);
    if (!kirmizi?.length && !beyaz?.length) return;
    this._bariyerGeo ||= {};
    const yukle = (ad) => (this._bariyerGeo[ad] ||= ikiliAl(`/api/model/bariyer?renk=${ad}`)
      .then(({ blok }) => geometri(blok('konum'), blok('normal'), blok('indeks'))));
    let geoler;
    try {
      geoler = await Promise.all([yukle('kirmizi'), yukle('beyaz')]);
    } catch { return; }                        // model yoksa harita duba olmadan çalışır
    if (sira !== this._bariyerSirasi) return;  // arada başka harita yüklendi
    [[kirmizi, 0xc62828], [beyaz, 0xe9e9e9]].forEach(([matrisler, hex], k) => {
      const sayi = (matrisler?.length || 0) / 16;
      if (!sayi) return;
      const mesh = new THREE.InstancedMesh(geoler[k], new THREE.MeshStandardMaterial({ color: hex, roughness: 0.75 }), sayi);
      mesh.instanceMatrix.array.set(matrisler);
      mesh.instanceMatrix.needsUpdate = true;
      mesh.userData.ortakGeometri = true;
      this.parkurGrubu.add(mesh);
    });
    this.iste();
  }

  // Hedef rota şeridi (navigation/gps_log.csv; üçgenleri sunucu hazırlar).
  _hedefRotaKur(konumlar) {
    if (this.hedefMesh) {
      this.yolGrubu.remove(this.hedefMesh);
      this.hedefMesh.geometry.dispose();
      this.hedefMesh = null;
    }
    if (konumlar?.length) {
      const mat = new THREE.MeshBasicMaterial({ color: this.palet.hedef, transparent: true, opacity: 0.55, depthWrite: false, side: THREE.DoubleSide });
      mat.userData.renk = 'hedef';
      const m = new THREE.Mesh(geometri(konumlar), mat);
      m.renderOrder = 1;
      this.hedefMesh = m;
      this.yolGrubu.add(m);
    }
  }

  rotaToplam() {
    return this.rotaToplamM;
  }

  // ------------------------------------------------------------- araç
  _aracKur() {
    const grup = new THREE.Group();
    // Basit gövde: gerçek model (sunucudaki model/arac.obj) yüklenene kadar ya da yüklenemezse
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

    // Haritada da görünsün diye üstten konum halkası (sabit: sürekli çizim gerektiren nabız animasyonu yok)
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
   * Aracın gerçek 3D modeli. OBJ sunucuda ayrıştırılır ve son çerçeveye (metre, Y yukarı,
   * ön -Z) çevrilmiş indeksli tampon olarak gelir; malzeme renkleri de sunucudan.
   */
  async aracModeliYukle(yol = '/api/model/arac') {
    try {
      const { meta, blok } = await ikiliAl(yol);
      if (!meta.boyut || !meta.parcalar?.length) throw new Error('model boş');
      const dis = new THREE.Group();
      meta.parcalar.forEach((p, i) => {
        const saydam = p.saydam != null;
        const mat = new THREE.MeshStandardMaterial({
          color: p.renk, roughness: p.puruz, metalness: p.metal, side: THREE.DoubleSide,
          ...(saydam ? { transparent: true, opacity: p.saydam, depthWrite: false } : {}),
        });
        dis.add(new THREE.Mesh(geometri(blok(`p${i}_konum`), blok(`p${i}_normal`), blok(`p${i}_indeks`)), mat));
      });
      dis.userData.boyut = meta.boyut;
      // Modelde tekerlek yok; çamurlukların içine lastik eklenir (çamurluk merkezleri ~boyun ±%33ü)
      const { boy, genislik } = meta.boyut;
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
      this.arac.add(dis);
      this.basitArac.visible = false;
      this.aracModeli = dis;
      this.iste();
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
    this.lidarGeo = new THREE.BufferGeometry();
    this.lidarGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * LIDAR_EN_COK), 3));
    this.lidarGeo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(3 * LIDAR_EN_COK), 3));
    this.lidarGeo.setDrawRange(0, 0);
    this.lidarNoktalari = new THREE.Points(this.lidarGeo, new THREE.PointsMaterial({
      size: 0.12, vertexColors: true, transparent: true, opacity: 0.95, depthWrite: false,
    }));
    this.lidarNoktalari.frustumCulled = false;
    this.arac.add(this.lidarNoktalari);

    // Nav2'nin engel olarak gördüğü noktalar (2D, yerde): kırmızı, daha büyük
    this.engelGeo = new THREE.BufferGeometry();
    this.engelGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * ENGEL_EN_COK), 3));
    this.engelGeo.setDrawRange(0, 0);
    this.engelNoktalari = new THREE.Points(this.engelGeo, new THREE.PointsMaterial({
      size: 0.28, color: 0xef4444, transparent: true, opacity: 0.95, depthWrite: false,
    }));
    this.engelNoktalari.frustumCulled = false;
    this.engelNoktalari.renderOrder = 3;
    this.arac.add(this.engelNoktalari);
  }

  /**
   * LiDAR ve Nav2 engel noktaları (`/api/lidar`, ikili): sunucu araç çerçevesinden ekran
   * çerçevesine çevirip renklendirir; burada yalnız tampona kopyalanır.
   */
  lidarAyarla(lidar, lidarRenk, engel) {
    const kopyala = (geo, ad, kaynak, enCok) => {
      const n = Math.min((kaynak?.length || 0) / 3, enCok);
      if (n) geo.attributes[ad].array.set(kaynak.subarray(0, n * 3));
      geo.attributes[ad].needsUpdate = true;
      return n;
    };
    const n = kopyala(this.lidarGeo, 'position', lidar, LIDAR_EN_COK);
    kopyala(this.lidarGeo, 'color', lidarRenk, LIDAR_EN_COK);
    this.lidarGeo.setDrawRange(0, n);
    this.engelGeo.setDrawRange(0, kopyala(this.engelGeo, 'position', engel, ENGEL_EN_COK));
    this.iste();
  }

  /** ZED durma çizgisi: aracın önünden ZED_DURMA_M ileride, araç çerçevesinde enine çizgi + etiket. */
  _zedCizgiKur() {
    const on = ARAC_BOY / 2 + this.zedM;
    const geo = new THREE.PlaneGeometry(ARAC_GENISLIK + 0.5, 0.14);
    geo.rotateX(-Math.PI / 2);
    geo.translate(0, 0.1, -on);
    this.zedCizgiMat = new THREE.MeshBasicMaterial({ color: 0x8a919b, transparent: true, opacity: 0.9, depthWrite: false, side: THREE.DoubleSide });
    this.zedCizgi = new THREE.Mesh(geo, this.zedCizgiMat);
    this.zedCizgi.renderOrder = 4;
    this.zedCizgi.visible = false;
    this.arac.add(this.zedCizgi);
    // Araç önünden çizgiye kadar soluk alan (ZED'in baktığı durma bölgesi)
    const alanGeo = new THREE.PlaneGeometry(ARAC_GENISLIK + 0.5, this.zedM);
    alanGeo.rotateX(-Math.PI / 2);
    alanGeo.translate(0, 0.04, -(ARAC_BOY / 2 + this.zedM / 2));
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
    let metin = null, renk = null, cizgiOpak = 0, alanOpak = 0;
    if (gorunur) {
      const esik = z.esik_m ?? this.zedM;
      if (z.engel === true) { renk = this.renkTehlike; metin = `ZED DUR · ${esik} m`; }
      else if (z.engel === false) { renk = this.renkIyi; metin = `ZED ${esik} m`; }
      else { renk = new THREE.Color(0x8a919b); metin = 'ZED kamera yok'; }
      if (kapali && z.engel != null) metin += ' (sürüşte kapalı)';
      cizgiOpak = kapali ? 0.55 : 0.95;
      alanOpak = z.engel === true ? 0.28 : z.engel === false ? 0.1 : 0.0;
    }
    const anahtar = metin ? `${metin}|${renk.getHexString()}|${cizgiOpak}|${alanOpak}` : null;
    if (anahtar === this.zedEtiketAnahtar && this.zedCizgi.visible === gorunur) return;
    this.zedCizgi.visible = gorunur;
    this.zedAlan.visible = gorunur;
    if (gorunur) {
      this.zedCizgiMat.color.copy(renk);
      this.zedCizgiMat.opacity = cizgiOpak;
      this.zedAlanMat.color.copy(renk);
      this.zedAlanMat.opacity = alanOpak;
    }
    this.zedEtiketAnahtar = anahtar;
    this.iste();
    if (this.zedEtiket) { this.arac.remove(this.zedEtiket); this.zedEtiket = null; }
    if (!metin) return;
    this.zedEtiket = etiketSprite(metin, `#${renk.getHexString()}`);
    this.zedEtiket.position.set(ARAC_GENISLIK / 2 + 0.4, 0.15, -(ARAC_BOY / 2 + this.zedM));
    this.zedEtiket.renderOrder = 5;
    this.arac.add(this.zedEtiket);
  }

  /** LiDAR kaçınma çizgisi: aracın önünden this.kacinmaM ileride enine çizgi, arası soluk alan + etiket. */
  _lidarCizgiKur() {
    const on = ARAC_BOY / 2 + this.kacinmaM;
    const geo = new THREE.PlaneGeometry(ARAC_GENISLIK + 0.9, 0.12);
    geo.rotateX(-Math.PI / 2);
    geo.translate(0, 0.11, -on);
    this.lidarCizgiMat = new THREE.MeshBasicMaterial({ color: 0x35c46a, transparent: true, opacity: 0.9, depthWrite: false, side: THREE.DoubleSide });
    this.lidarCizgi = new THREE.Mesh(geo, this.lidarCizgiMat);
    this.lidarCizgi.renderOrder = 4;
    this.lidarCizgi.visible = false;
    this.arac.add(this.lidarCizgi);
    const alanGeo = new THREE.PlaneGeometry(ARAC_GENISLIK + 0.9, this.kacinmaM);
    alanGeo.rotateX(-Math.PI / 2);
    alanGeo.translate(0, 0.03, -(ARAC_BOY / 2 + this.kacinmaM / 2));
    this.lidarAlanMat = new THREE.MeshBasicMaterial({ color: 0x35c46a, transparent: true, opacity: 0.0, depthWrite: false });
    this.lidarAlan = new THREE.Mesh(alanGeo, this.lidarAlanMat);
    this.lidarAlan.visible = false;
    this.arac.add(this.lidarAlan);
    this.lidarEtiket = null;
    this.lidarEtiketAnahtar = null;
  }

  /**
   * LiDAR kaçınma durumu (auto_avoidance /nav2_avoidance/state). null: denetçi çalışmıyor → gizli.
   * NORMAL/COOLDOWN yeşil · PLANNING/NAVIGATING turuncu · STOPPING/BLOCKED kırmızı. kapali: virajda/parkta LiDAR kapalı.
   */
  lidarKacinmaDurumu(durum, kapali) {
    const gorunur = durum != null;
    let metin = null, renk = null;
    if (gorunur) {
      if (durum === 'STOPPING' || durum === 'BLOCKED') { renk = this.renkTehlike; metin = 'Nav2 DUR'; }
      else if (durum === 'PLANNING') { renk = this.renkUyari; metin = 'Nav2 ENGEL · rota'; }
      else if (durum === 'NAVIGATING') { renk = this.renkUyari; metin = 'Nav2 KAÇIŞ'; }
      else { renk = this.renkIyi; metin = `Nav2 ${this.kacinmaM} m`; }
      if (kapali) metin += ' (kapalı)';
    }
    const anahtar = metin ? `${metin}|${renk.getHexString()}` : null;
    if (anahtar === this.lidarEtiketAnahtar && this.lidarCizgi.visible === gorunur) return;
    this.lidarEtiketAnahtar = anahtar;
    this.lidarCizgi.visible = gorunur;
    this.lidarAlan.visible = gorunur;
    if (gorunur) {
      this.lidarCizgiMat.color.copy(renk);
      this.lidarCizgiMat.opacity = kapali ? 0.4 : 0.9;
      this.lidarAlanMat.color.copy(renk);
      this.lidarAlanMat.opacity = kapali ? 0.0 : (renk === this.renkIyi ? 0.06 : 0.18);
    }
    if (this.lidarEtiket) { this.arac.remove(this.lidarEtiket); this.lidarEtiket = null; }
    if (metin) {
      this.lidarEtiket = etiketSprite(metin, `#${renk.getHexString()}`);
      this.lidarEtiket.position.set(-(ARAC_GENISLIK / 2 + 0.5), 0.15, -(ARAC_BOY / 2 + this.kacinmaM));
      this.lidarEtiket.renderOrder = 5;
      this.arac.add(this.lidarEtiket);
    }
    this.iste();
  }

  /** Ayarlar panelinden gelen ölçüler: ZED durma ve Nav2 kaçınma çizgileri yeni mesafeye taşınır. */
  olculeriAyarla({ zed, kacinma, ufuk } = {}) {
    const z = Number.isFinite(zed) && zed > 0 ? zed : this.zedM;
    const k = Number.isFinite(kacinma) && kacinma > 0 ? kacinma : this.kacinmaM;
    const u = Number.isFinite(ufuk) && ufuk > 0 ? ufuk : this.ufukM;
    if (z === this.zedM && k === this.kacinmaM && u === this.ufukM) return;
    for (const m of [this.zedCizgi, this.zedAlan, this.zedEtiket, this.lidarCizgi, this.lidarAlan, this.lidarEtiket, this.koridor]) {
      if (!m) continue;
      this.arac.remove(m);
      m.geometry?.dispose?.();
    }
    this.zedM = z;
    this.kacinmaM = k;
    this.ufukM = u;
    this._koridorKur();
    this._zedCizgiKur();
    this._lidarCizgiKur();
    this.iste();
  }

  _koridorKur() {
    const geo = new THREE.PlaneGeometry(ARAC_GENISLIK, this.ufukM);
    geo.rotateX(-Math.PI / 2);
    geo.translate(0, 0.035, -(ARAC_BOY / 2 + this.ufukM / 2));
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
    this.iste();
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
    this.iste();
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
    this.iste();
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
    this.iste();
  }

  yakinlastir(oran) {
    const hedef = this.kontrol.target;
    const ofs = this.haritaKamera.position.clone().sub(hedef).multiplyScalar(oran);
    const d = THREE.MathUtils.clamp(ofs.length(), this.kontrol.minDistance, this.kontrol.maxDistance);
    ofs.setLength(d);
    this.haritaKamera.position.copy(hedef).add(ofs);
    this.kontrol.update();
    this.iste();
  }

  // ------------------------------------------------------------- telemetri
  /** Yoklama verisi (≈4 Hz). Yalnız görünen bir şey değiştiyse kare ister. */
  telemetri(t) {
    let degisti = false;
    if (t && t.lat != null && t.lon != null) {
      const p = this.izdus(t.lat, t.lon);
      if (!this.konum || this.konum.x !== p.x || this.konum.z !== p.z) degisti = true;
      this.konum = p;
      if (!this._gercekKonumVar) {
        this._gercekKonumVar = true;
        this.gorunen = { ...p };
        if (this.takipModu) this._haritaVarsayilan();
      }
      const yonDeg = t.yon ?? t.cog;
      if (yonDeg != null) {
        const yon = yonDeg * Math.PI / 180;
        if (yon !== this.yon || !this._yonVar) degisti = true;
        this.yon = yon;
        this._yonVar = true;
      }
      const son = this.iz[this.iz.length - 1];
      if (!son || Math.hypot(son.x - p.x, son.z - p.z) > 0.4) {
        const dizi = this.izGeo.attributes.position.array;
        if (this.iz.length >= 2000) {
          // Halka tampon yerine kaydırma: en eskiyi at, kalanı bir nokta öne al (tek kopya)
          this.iz.shift();
          dizi.copyWithin(0, 3);
        }
        this.iz.push(p);
        const i = this.iz.length - 1;
        dizi[i * 3] = p.x; dizi[i * 3 + 1] = 0.06; dizi[i * 3 + 2] = p.z;
        this.izGeo.attributes.position.needsUpdate = true;
        this.izGeo.setDrawRange(0, this.iz.length);
      }
    } else {
      if (this.konum) degisti = true;
      this.konum = null;
    }
    const kacinma = t?.kacinma ?? null;
    if (kacinma !== this.kacinma) degisti = true;
    this.kacinma = kacinma;
    // LiDAR/engel tamponları ayrıca gelir (lidarAyarla); konum yokken gösterilmez
    if (this.lidarNoktalari.visible !== !!this.konum) degisti = true;
    this.lidarNoktalari.visible = !!this.konum;
    this.engelNoktalari.visible = !!this.konum;
    if (this._nav2Yol('stable', t?.stable_gps, t?.stable_gps_id, 0.9, 0.07)) degisti = true;
    if (this._nav2Yol('escape', t?.escape_gps, t?.escape_gps_id, 0.9, 0.08)) degisti = true;
    if (degisti) this.iste();
  }

  _nav2PaySil(ad) {
    const m = this.nav2Pay[ad];
    if (!m) return;
    this.yolGrubu.remove(m);
    nesneyiSerbestBirak(m);
    this.nav2Pay[ad] = null;
  }

  /** Nav2 yolunu (kimliği değiştiyse) yeniden kurar; kurduysa true. */
  _nav2Yol(ad, noktalar, kimlik, genislik, y) {
    if (kimlik === this.nav2Kimlik[ad]) return false;
    this.nav2Kimlik[ad] = kimlik;
    if (this.nav2Mesh[ad]) {
      this.yolGrubu.remove(this.nav2Mesh[ad]);
      nesneyiSerbestBirak(this.nav2Mesh[ad]);
      this.nav2Mesh[ad] = null;
    }
    this._nav2PaySil(ad);
    if (!noktalar || noktalar.length < 2) return true;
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
    return true;
  }

  // ------------------------------------------------------------- çizim
  /** Bir kare çizer. Yumuşatma ya da kamera hareketi sürüyorsa true döner (bir kare daha gerekir). */
  ciz(alanlar, dt) {
    const { takip, harita } = alanlar;
    const w = window.innerWidth, h = window.innerHeight;
    const r = this.renderer;
    if (this._boyut?.w !== w || this._boyut?.h !== h) {
      r.setSize(w, h, false);
      this._boyut = { w, h };
    }
    this.haritaAlani = harita;
    this.kareSayisi++;

    // Yumuşatma
    // Araç her zaman çizilir: konum yoksa hedef rotanın başında park hâlinde
    const k = 1 - Math.exp(-dt * 6);
    const canli = !!this.konum;
    const park = canli ? null : this._parkKonumu();
    const hedefP = canli ? this.konum : park;
    // Yön bilgisi (LIO/COG) yoksa araç sabit kuzeye değil rota yönüne bakar
    const hedefYon = canli && this._yonVar ? this.yon : (park || this._parkKonumu()).yon;
    if (!this.gorunen) {
      this.gorunen = { x: hedefP.x, z: hedefP.z };
      this.gorunenYon = hedefYon;
    }
    if (Math.hypot(hedefP.x - this.gorunen.x, hedefP.z - this.gorunen.z) > 30) {
      this.gorunen = { x: hedefP.x, z: hedefP.z };
      this.gorunenYon = hedefYon;
    }
    const kalanM = Math.hypot(hedefP.x - this.gorunen.x, hedefP.z - this.gorunen.z);
    const kalanYon = aciFarki(this.gorunenYon, hedefYon);
    let yumusuyor = true;
    if (kalanM < DURGUN_M && Math.abs(kalanYon) < DURGUN_RAD) {
      // Hedefe vardı: tam oturt, kare istemeyi bırak
      this.gorunen.x = hedefP.x;
      this.gorunen.z = hedefP.z;
      this.gorunenYon = hedefYon;
      yumusuyor = false;
    } else {
      this.gorunen.x += (hedefP.x - this.gorunen.x) * k;
      this.gorunen.z += (hedefP.z - this.gorunen.z) * k;
      this.gorunenYon += kalanYon * k;
    }
    this.arac.visible = true;
    this.arac.position.set(this.gorunen.x, 0, this.gorunen.z);
    this.arac.rotation.y = -this.gorunenYon;
    const durum = canli ? this.kacinma : null;
    const renk = durum === 'BLOCKED' || durum === 'STOPPING' ? this.renkTehlike
      : durum === 'NAVIGATING' || durum === 'PLANNING' ? this.renkUyari : this.renkIyi;
    this.koridorMat.color.copy(renk);
    this.koridorMat.opacity = durum ? 0.32 : 0.0;
    this._canli = canli;

    // Takip modunda harita aracı izler
    if (this.takipModu) {
      const hedef = this.kontrol.target;
      const dx = this.gorunen.x - hedef.x, dz = this.gorunen.z - hedef.z;
      hedef.x += dx; hedef.z += dz;
      this.haritaKamera.position.x += dx;
      this.haritaKamera.position.z += dz;
    }
    const kameraOynuyor = this.kontrol.update();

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
      for (const c of this.planGrubu.children) c.visible = true;
      this._etiketleriAyikla(harita);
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
      for (const c of this.planGrubu.children) if (c.userData.sadeceHarita) c.visible = false;
      r.render(this.sahne, this.takipKamera);
    }
    return yumusuyor || kameraOynuyor;
  }

  /**
   * Harita etiketleri (pinler) ekranda üst üste binmesin: her etiketin ekrandaki kutusu
   * hesaplanır, öncekiyle çakışan gizlenir. Yakınlaşınca yer açılır, etiket geri gelir.
   * Önce eklenen katmanlar (A* noktaları, davranışlar) öncelikli.
   */
  _etiketleriAyikla(alan) {
    const k = alan.height / (2 * Math.tan(THREE.MathUtils.degToRad(this.haritaKamera.fov / 2)));
    const p = new THREE.Vector3();
    const yerlesen = [];
    for (const g of this.planGrubu.children) {
      if (!g.userData.sadeceHarita) continue;
      for (const s of g.children) {
        if (!s.isSprite) continue;
        p.copy(s.position).project(this.haritaKamera);
        if (p.z > 1) { s.visible = false; continue; }
        const x = (p.x + 1) / 2 * alan.width, y = (1 - p.y) / 2 * alan.height;
        const w = s.scale.x * k, h = s.scale.y * k;   // sizeAttenuation kapalı: piksel boyu sabit
        const r = { l: x - w / 2 - 2, r: x + w / 2 + 2, t: y - h - 2, b: y + 2 };
        const cakisiyor = yerlesen.some((q) => r.l < q.r && r.r > q.l && r.t < q.b && r.b > q.t);
        s.visible = !cakisiyor;
        if (!cakisiyor) yerlesen.push(r);
      }
    }
  }

  _gorunum(alan, h) {
    const y = h - alan.bottom;
    this.renderer.setScissor(alan.left, y, alan.width, alan.height);
    this.renderer.setViewport(alan.left, y, alan.width, alan.height);
  }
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
  ctx.font = `600 ${12 * olcek}px system-ui, sans-serif`;
  const w = Math.max(26 * olcek, ctx.measureText(metin).width + 18 * olcek);
  const h = 26 * olcek;
  c.width = w;
  c.height = h + 8 * olcek;
  ctx.font = `600 ${12 * olcek}px system-ui, sans-serif`;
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
  const yukseklik = 0.03;
  sprite.scale.set(yukseklik * c.width / c.height, yukseklik, 1);
  sprite.center.set(0.5, 0);
  etiketOnbellek.set(anahtar, { malzeme, olcek: sprite.scale.clone() });
  return sprite;
}

// Çizgiyi soluna (ofset > 0) ya da sağına (ofset < 0) paralel kaydırır. Noktalar {x,z}; seritGeo ile aynı yön kuralı.
// Yalnız küçük, sık değişen katmanlar için (A* önizleme, anlık rota, Nav2 yolları); sabit
// parkur ve hedef rota şeritleri sunucuda (sahne_veri.rs `serit`) aynı kuralla üretilir.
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
  return geometri(new Float32Array(konumlar));
}
