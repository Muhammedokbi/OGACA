// Rust sunucunun "OGB1" ikili paketlerini okur (bkz. rust/crates/ogaca_ekran/src/sahne_veri.rs).
// Biçim: "OGB1" | u32 meta uzunluğu | meta JSON | veri. Bloklar kopyalanmadan tiplenmiş dizi olarak verilir.

const SIHIR = 0x3142474f;   // "OGB1" küçük uçlu

export function ikiliCoz(tampon) {
  const dv = new DataView(tampon);
  if (tampon.byteLength < 8 || dv.getUint32(0, true) !== SIHIR) throw new Error('ikili paket biçimi tanınmadı');
  const n = dv.getUint32(4, true);
  const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(tampon, 8, n)));
  const taban = 8 + n;
  const blok = (ad) => {
    const b = meta.bloklar?.[ad];
    if (!b) return null;
    const [ofset, sayi, tur] = b;
    return tur === 'u32' ? new Uint32Array(tampon, taban + ofset, sayi) : new Float32Array(tampon, taban + ofset, sayi);
  };
  return { meta, blok };
}

export async function ikiliAl(yol) {
  const yanit = await fetch(yol, { cache: 'no-store' });
  if (!yanit.ok) throw new Error(`${yol}: ${yanit.status}`);
  return ikiliCoz(await yanit.arrayBuffer());
}
