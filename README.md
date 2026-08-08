# BalloonPopping PID Demo

一個「按一個按鈕就懂」的單頁教學示範，說明火箭 Roll 軸控制裡 **為什麼只有 P 不夠、要加 I、要加 D**。可直接部署到 GitHub Pages，離線可用。

## 教學重點

同一支被側風吹歪 12° 的火箭要轉回 0°，只換控制器：

- **P**：出力正比於現在的偏差。側風一直在，偏差一小力氣就小 → **卡在 4.6° 回不到目標**（穩態誤差）。
- **PD**：加了 D 只是把晃動壓下來，**一樣卡在 4.6°**——證明少了 I 就補不回來。
- **PI**：I 把長期偏差補回來、回到 0°，但會**衝過頭**。
- **PID**：再加 D 提前煞車，**又快又穩**剛好停在 0°。

按 P → PI → PID 三個按鈕，就能一路看懂。

## 檔案

- `site/index.html` — 單頁示範（互動選控制器 + 原理 + 自己玩沙盒 + 講者腳本）
- `site/assets/app.css` — 深色主題（沿用 BalloonPopping 環境配色），RWD
- `site/assets/app.js` — 純瀏覽器的一軸 Roll 模擬與火箭場景
- `site/compare.html`、`site/guide.html` — 舊網址，會自動導向單頁對應段落
- `.github/workflows/pages.yml` — GitHub Pages 部署

## 本機執行

```bash
cd site
python -m http.server 4173
```

開啟 <http://localhost:4173/>。下載後不需要任何套件、伺服器或網路連線。

## 部署到 GitHub Pages

1. 把整個專案推到 GitHub repo 的 `main` 分支。
2. 開 `Settings → Pages`，Source 選 `GitHub Actions`。
3. 內建的 workflow 會部署 `site/` 目錄。

## 範圍說明

這是解釋 P、I、D 差異用的**一軸 Roll 教學模型**，不是正式競賽的六自由度模擬，教學分數也不是競賽分數。Demo 中顯示的動作限制：TVC ±15° / 60°/s，Roll ±10 N·m / 20 N·m/s。
