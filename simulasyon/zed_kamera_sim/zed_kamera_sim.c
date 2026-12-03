// ZED kamera kütüphanesinin (libogaca_zed_camera.so) simülasyon karşılığı.
//
// navigation/zed_camera_native.py aynı C arayüzünü yükler (OGACA_ZED_CAMERA_LIBRARY ile
// değiştirilebilir). Bu kütüphane Gazebo ön kamerasını, kontrolcünün (127.0.0.1:5601)
// gönderdiği kareler olarak okur; böylece serit_zed_gozlemci.py (YOLOPv2) ve diğer
// gözlemciler DEĞİŞTİRİLMEDEN simülasyon görüntüsüyle çalışır.
// Kare protokolü: uint32 genişlik, uint32 yükseklik (little endian), ardından BGR baytları.
// Derinlik istenirse (open(..., depth=1): engel gözlemcisi) 5602 portuna bağlanılır ve BGR'nin
// ardından w*h float32 derinlik (metre) gelir; istenmezse (şerit gözlemcisi) 5601.
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

typedef struct {
  int fd;
  uint32_t w, h;
  uint8_t *bgr;
  size_t kapasite;
  int derinlikli;
  float *derinlik;
  size_t derinlik_kapasite;
} Kamera;

static int tam_oku(int fd, void *hedef, size_t n) {
  uint8_t *p = (uint8_t *)hedef;
  while (n) {
    ssize_t r = recv(fd, p, n, 0);
    if (r <= 0) return -1;
    p += r;
    n -= (size_t)r;
  }
  return 0;
}

void *ogaca_zed_camera_create(void) { return calloc(1, sizeof(Kamera)); }

int ogaca_zed_camera_open(void *o, uint32_t serial, int resolution, int fps, int depth) {
  (void)serial; (void)resolution; (void)fps;
  Kamera *k = (Kamera *)o;
  k->derinlikli = depth != 0;
  const char *adres = getenv("OGACA_SIM_KAMERA_ADRES");
  int port = getenv("OGACA_SIM_KAMERA_PORT") ? atoi(getenv("OGACA_SIM_KAMERA_PORT")) : (k->derinlikli ? 5602 : 5601);
  for (int deneme = 0; deneme < 20; ++deneme) {  // kontrolcü birkaç sn geç açılabilir
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in a = {0};
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    inet_pton(AF_INET, adres ? adres : "127.0.0.1", &a.sin_addr);
    if (connect(fd, (struct sockaddr *)&a, sizeof a) == 0) {
      int bir = 1;
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &bir, sizeof bir);
      k->fd = fd;
      return 0;
    }
    close(fd);
    sleep(1);
  }
  return 1;
}

int ogaca_zed_camera_grab(void *o, int with_image) {
  (void)with_image;
  Kamera *k = (Kamera *)o;
  if (k->fd <= 0) return 1;
  uint32_t baslik[2];
  if (tam_oku(k->fd, baslik, sizeof baslik)) return 2;
  size_t n = (size_t)baslik[0] * baslik[1] * 3;
  if (n == 0 || n > 64u * 1024 * 1024) return 3;
  if (n > k->kapasite) {
    free(k->bgr);
    k->bgr = (uint8_t *)malloc(n);
    k->kapasite = n;
    if (!k->bgr) return 4;
  }
  if (tam_oku(k->fd, k->bgr, n)) return 2;
  if (k->derinlikli) {
    size_t dn = (size_t)baslik[0] * baslik[1];
    if (dn > k->derinlik_kapasite) {
      free(k->derinlik);
      k->derinlik = (float *)malloc(dn * sizeof(float));
      k->derinlik_kapasite = dn;
      if (!k->derinlik) return 4;
    }
    if (tam_oku(k->fd, k->derinlik, dn * sizeof(float))) return 2;
  }
  k->w = baslik[0];
  k->h = baslik[1];
  return 0;
}

uint32_t ogaca_zed_camera_width(const void *o) { return ((const Kamera *)o)->w; }
uint32_t ogaca_zed_camera_height(const void *o) { return ((const Kamera *)o)->h; }
float *ogaca_zed_camera_depth(const void *o) { return ((const Kamera *)o)->derinlik; }
uint8_t *ogaca_zed_camera_bgr(const void *o) { return ((const Kamera *)o)->bgr; }

void ogaca_zed_camera_close(void *o) {
  Kamera *k = (Kamera *)o;
  if (k->fd > 0) close(k->fd);
  k->fd = 0;
}

void ogaca_zed_camera_destroy(void *o) {
  Kamera *k = (Kamera *)o;
  free(k->bgr);
  free(k->derinlik);
  free(k);
}
