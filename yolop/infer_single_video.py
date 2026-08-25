"""CLRNet video çıkarımı için geriye uyumlu giriş noktası."""

from lane_detection.clrnet_entrypoint import run_clrnet_script


if __name__ == "__main__":
    run_clrnet_script("infer_single_video.py")

