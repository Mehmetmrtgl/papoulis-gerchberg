#!/usr/bin/env python3
"""FoundationStereo (NVlabs, resmi depo ~/foundationstereo/repo, ağırlık 23-51-11) ile KITTI fark haritaları (GPU).
  python3 fs_kos.py <dizi> --cikti <klasör> [--kare_sayisi N]
Girdi image_02 / image_03 (düzeltilmiş renkli, k_ortak.Dizi.goruntu_yolu; SGBM ile aynı görüntüler), imageio ile RGB.
Çıkarım scripts/run_demo.py'nin varsayılanlarıyla: ölçek 1, hiera 0, valid_iters 32, autocast, InputPadder(32);
remove_invisible 1 (x − d < 0 olan pikseller geçersiz). Çıktı <klasör>/<kare:06d>.png = fark × 256 (uint16; 0 geçersiz),
<klasör>/sure.json: kare başına ağ süresi (cuda.synchronize ile, ilk 5 kare ısınma olarak ayrıca)."""
import argparse
import json
import os
import sys
import time

import cv2
import imageio
import numpy as np
import torch

FS = "/home/mehmet/foundationstereo/repo"
sys.path.insert(0, FS)
sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
from omegaconf import OmegaConf  # noqa: E402
from core.foundation_stereo import FoundationStereo  # noqa: E402
from core.utils.utils import InputPadder  # noqa: E402
import k_ortak as ko  # noqa: E402

CKPT = "/home/mehmet/foundationstereo/agirlik/pretrained_models/23-51-11/model_best_bp2.pth"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--cikti", required=True)
    ap.add_argument("--kare_sayisi", type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.cikti, exist_ok=True)
    torch.autograd.set_grad_enabled(False)
    cfg = OmegaConf.load(f"{os.path.dirname(CKPT)}/cfg.yaml")
    if "vit_size" not in cfg:
        cfg["vit_size"] = "vitl"
    cfg.update(dict(scale=1, hiera=0, valid_iters=32, remove_invisible=1))
    model = FoundationStereo(OmegaConf.create(cfg))
    ck = torch.load(CKPT, weights_only=False)
    model.load_state_dict(ck["model"])
    model.cuda().eval()
    D = ko.Dizi(a.dizi)
    n = D.n if not a.kare_sayisi else min(D.n, a.kare_sayisi)
    sure = []
    for i in range(n):
        y = f"{a.cikti}/{i:06d}.png"
        if os.path.exists(y):
            continue
        i0 = imageio.imread(D.goruntu_yolu(i, "02"))[..., :3]
        i1 = imageio.imread(D.goruntu_yolu(i, "03"))[..., :3]
        H, W = i0.shape[:2]
        t0 = torch.as_tensor(i0).cuda().float()[None].permute(0, 3, 1, 2)
        t1 = torch.as_tensor(i1).cuda().float()[None].permute(0, 3, 1, 2)
        torch.cuda.synchronize()
        bas = time.time()
        pad = InputPadder(t0.shape, divis_by=32, force_square=False)
        t0, t1 = pad.pad(t0, t1)
        with torch.autocast("cuda", enabled=True):
            d = model.forward(t0, t1, iters=32, test_mode=True)
        d = pad.unpad(d.float())
        torch.cuda.synchronize()
        sure.append(time.time() - bas)
        d = d.cpu().numpy().reshape(H, W)
        xx = np.arange(W)[None, :].repeat(H, 0)
        gec = np.isfinite(d) & (d > 0) & (xx - d >= 0)
        cv2.imwrite(y, np.where(gec, np.clip(np.round(d * 256), 1, 65535), 0).astype(np.uint16))
        if i % 200 == 0:
            print(f"{a.dizi} {i}/{n} {sure[-1]:.3f} s", flush=True)
    s = np.array(sure[5:] if len(sure) > 5 else sure)
    json.dump(dict(dizi=a.dizi, kare=n, islenen=len(sure), ag_s_ortanca=float(np.median(s)) if len(s) else None,
                   ag_s_ortalama=float(s.mean()) if len(s) else None, isinma_s=[float(x) for x in sure[:5]],
                   gpu=torch.cuda.get_device_name(0), torch=torch.__version__, agirlik="23-51-11 (ViT-L)"),
              open(f"{a.cikti}/sure_{a.dizi}.json", "w"), indent=1)
    print("bitti", a.dizi, len(sure), flush=True)


if __name__ == "__main__":
    main()
