"""CLRNet alan uyarlama aracı için geriye uyumlu giriş noktası."""

from lane_detection.clrnet_entrypoint import run_clrnet_script


if __name__ == "__main__":
    run_clrnet_script("teknofest_lane_preprocess.py")

