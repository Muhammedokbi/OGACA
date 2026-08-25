# Kaçınma Manevrası Ayar Notları

## nav2_params.yaml (planner_server > GridBased)
- `minimum_turning_radius` — Planner'ın çizeceği en keskin dönüş yarıçapı (direksiyon sınırı). Düşürülürse daha keskin/dar dönüşlere izin verir, aracın gerçek mekanik minimumunun altına inerse direksiyon takip hatası/salınım olabilir.

## auto_avoidance.yaml
- `collision_horizon_m` — Kaç metre ileriye kadar tarama yapıp engel arayacağı (tetikleme mesafesi). Büyütülürse manevra engelden daha uzaktayken başlar.
- `collision_padding_m` — Tetiklenme anında araç gövdesine eklenen güvenlik payı. Büyütülürse tetiklenme biraz daha erken/rahat olur.
- `goal_min_forward_m` — Kaçış hedefinin, tetiklenme noktasından en az kaç metre ileride olacağı (manevranın taban uzunluğu).
- `goal_extra_beyond_obstacle_m` — Kaçış hedefinin, engelin ötesine ekstra kaç metre konacağı. `base = max(goal_min_forward_m, obstacle_x + goal_extra_beyond_obstacle_m)`.
- `max_escape_steering_deg` — Kaçış rotası takibi için hesaplanan direksiyon açısının üst sınırı (derece).

## Değişim geçmişi (bugün)
| Ayar | Eski | Yeni | Sebep |
|---|---|---|---|
| minimum_turning_radius | 3.1 → 2.5 | 1.8 | direksiyon çok az kırılıyordu, kavis sığ kalıyordu |
| goal_min_forward_m | 5.0 → 8.0 | 4.0 | manevra çok kısaydı, sonra çok uzağa gitti |
| goal_extra_beyond_obstacle_m | 3.0 → 5.0 | 1.5 | aynı sebep, artık yakından/keskin dönüp arkasından geçiyor |
| collision_horizon_m | 5.5 → 7.5 → | 5.5 | 7.5 iken engel çok uzaktayken tetikleniyordu, geri alındı |
| collision_padding_m | 0.6 → 0.9 → | 0.6 | aynı sebeple geri alındı |

## Değişim geçmişi (2026-08-24)
| Ayar | Eski | Yeni | Sebep |
|---|---|---|---|
| max_reverse_length_m | 0.02 → 1.0 | 2.5 | 2cm çok sertti - Nav2'nin dar dönüşlerde ürettiği birkaç cm'lik geri segmenti bile reddedip 3 aday da (fast_first_feasible dahil) elenip BLOCKED'a düşüyordu, rota RViz'de çizilip GPS'e hiç gönderilmiyordu. 1.0'a çıkarıldıktan sonra SAHADA (canlı log) yine yetersiz çıktı - gerçek adaylar 1.37m'ye kadar geri segment içeriyordu, 2.5'e çıkarıldı |
| max_backward_excursion_m | 0.05 → 0.5 | 1.5 | aynı sebep/belirti, aynı sahada tekrar yetersiz çıktığı için orantılı büyütüldü |
| max_direction_changes | 1 | 5 | aynı canlı logda adayların çoğu (2-4 yön değişimi) bu limite takılıp reddediliyordu - `yon_degisimi=2/3/4` mesajlarıyla iki ayrı engel karşılaşmasında da BLOCKED'a düşüldüğü doğrulandı |

**Not:** Bu üç ayar da `direction_change_penalty`/`reverse_length_penalty` ile skor içinde zaten cezalandırılıyor - sert reddetmek yerine gevşetildi, "kötü ama var olan" bir kaçış rotası, "hiç rota yok, araç BLOCKED" durumundan güvenlik açısından tercih ediliyor.

**Kalan bilinen sorun:** Aynı logda bazı adaylar reddedilmeden ÖNCE Nav2 planner'ın kendisi "no valid path found" (status=6, code=208) hatası veriyor - bu bizim reddetme filtrelerimizle ilgili değil, SMAC Hybrid planlayıcının o (retry ile uzatılmış) hedefe hiç yol bulamaması. Bu ayrı bir konu, muhtemelen costmap/inflation_radius ya da hedefin haritanın kullanılabilir alanı dışına düşmesiyle ilgili - henüz araştırılmadı.

## Değişim geçmişi (2026-08-24, devam)
- **"rota hep spiral/arkaya dönüş çiziyor" sorunu** — kaçış hedefi tetiklenme anındaki TAM yönle (`trigger_pose[2]`) bitmeye zorlanıyordu; Nav2 kısa mesafede o kesin açıyı tutturmaya çalışınca bazen spiral bazen de "geriye dönmeye çalışan" keskin bir kavis çiziyordu.
  - **1. deneme** (`goal_planning_buffer_m` + `truncate_path_by_length` + `trim_trailing_spiral`): SAHADA test edilince rota beklenenden çok daha kısa/kopuk göründü (muhtemelen ikisinin üst üste binip rotayı gereğinden fazla kırpması) - **GERİ ALINDI** (`git checkout`).
  - **2. deneme (şu an aktif)**: SADECE `goal_planning_buffer_m: 6.0` + `truncate_path_by_length` - `trim_trailing_spiral` bu sefer YOK (double-trim riskini azaltmak için). Nav2'den gerçek aday mesafesinden (`distance`) 6m DAHA UZAK bir hedef isteniyor, dönen rota gerçek mesafeye geri kırpılıyor. TAM hedef yönünü tutturma zorunluluğu kırpılan (kullanılmayan) kısımda kalıyor.
  - **Henüz sahada test edilmedi** - bir önceki deneme de mantıken doğru görünüp sahada bozuk çıkmıştı, bu yüzden dikkatli test edilmeli.
  - **Bilinen ödün:** `goal_planning_buffer_m` kadar ekstra mesafe için de geçerli/uygun bir costmap alanı gerekiyor - en uzak retry adaylarında (zaten var olan "no valid path found" sorunu) bu payı biraz daha kötüleştirebilir.
