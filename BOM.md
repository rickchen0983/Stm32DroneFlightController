# MAK 5 吋四軸機零件表（BOM）

新機採 4S、四合一電變及 ELRS 2.4 GHz。數量以一台計算，尚未完成試裝、負載量測及飛行驗證。

**下單前先確認以下兩項。**

1. MAK 5 吋的賣場版本待確認。開發板約 120 × 56 mm，須比對機架淨空、電池位置和槳葉掃過的範圍。
2. 確認電變能接受 3.3 V、50 Hz、1000～2000 μs 的單向 PWM。現有韌體使用台架測試設定，未驗證此款 ESC。

## 已有設備

| 品項 | 型號 | 數量 | 備註 |
|---|---|---:|---|
| 遙控器 | [RadioMaster T8L](https://radiomasterrc.com/products/t8l-radio-controller) | 1 台 | 確認已有兩顆適用的 18650 電池，機上仍需接收器 |
| 飛控開發板 | [STM32L476G-DISCO MB1184C](https://www.st.com/resource/en/user_manual/dm00172179.pdf) | 1 塊 | 規劃絕緣固定座與供電 |

## 新機採購清單

型號連結供比對規格。蝦皮連結沿用先前的搜尋結果，庫存、售價及商品選項未重新確認。

| 品項 | 建議型號與規格 | 數量 | 蝦皮台灣 | 備註 |
|---|---|---:|---|---|
| 機架 | MAK 5 吋，參考 [GEPRC GEP-MK5 Wide X](https://geprc.com/product/geprc-gep-mk5-frame/) | 1 套 | 待找 | 參考軸距 225 mm，核對馬達孔距 16 × 16 mm、電變孔距 30.5 × 30.5 mm |
| 無刷馬達 | [EMAX ECO II 2207 2400KV](https://shop.emaxmodel.com/collections/top-selling/products/emax-eco-ii-series-2207-3-6s-1700kv-1900kv-2400kv-brushless-motor-for-rc-drone-fpv-racing) | 4 顆 | 待找 | 選 2400KV 版本 |
| 四合一 ESC | [Hobbywing XRotor Micro 60A 4in1 BLHeli_32，30902063](https://www.hobbywing.com/en/index.php/products/xrotor-micro-60a-4in1-blheli-32-dshot1200117) | 1 塊 | 待找 | 確認上述 PWM 條件及附帶線材 |
| 三葉槳 | [HQProp 5 × 4.3 × 3 V1S](https://www.hqprop.com/c/5quot-0379?Sort=3d) | 1 組 4 支 | 待找 | 正反各 2 支，另可備 1 組。搭配此馬達的電流待測 |
| 接收器 | [RadioMaster RP1 V2 2.4 GHz ELRS](https://radiomasterrc.com/products/rp1-expresslrs-2-4ghz-nano-receiver) | 1 個 | [RP1 選項](https://shopee.tw/product/193623894/40215261132) | 確認含本體及天線，核對 T8L 與 RP1 的 ELRS 韌體主版本 |
| 姿態感測器 | GY-521 ／ MPU6050 | 1 塊 | [商品](https://shopee.tw/product/10207300/80225164) | 確認供電及 I²C 上拉至 3.3 V |
| 動力電池 | [Tattu R-Line V5.0 4S 1550mAh 150C XT60，TAA15504S15X6](https://gensace.de/collections/lipo-battery/products/taa15504s15x6) | 2 顆 | 待找 | 每次裝 1 顆，另 1 顆備用 |
| 外接穩壓器 | Hobbywing UBEC 3A 5V／6V | 1 個 | [商品](https://shopee.tw/product/193623894/7559114917) | 確認支援 4S，選 5 V。勿與 ESC 的 BEC 輸出並聯 |
| 安裝與配線 | 絕緣固定座、避震件、電池束帶、止滑墊、XT60 電源線、訊號線、熱縮套管、ESC 指定電容 | 1 批 | 待找 | 先清點機架和 ESC 附件，再補缺件 |

## 地面設備與選配

| 品項 | 數量 | 備註 |
|---|---:|---|
| [SkyRC B6neo 平衡充電器](https://shopee.tw/product/990725383/41610710518) | 1 台 | 已有支援 4S LiPo 的平衡充電器可省略，另確認輸入電源與線材 |
| [低電壓警報器](https://shopee.tw/product/73169819/18503010808) | 1 個 | 選配，確認支援 4S |

本表未含 FPV 相機、圖傳及眼鏡。

## 專案對照

- [接收器設定](App/Communiocation/receiver_config.h) 預設 ELRS CRSF，接收器 TX 接 PB7。核對 CH1～4 順序及 CH5 解鎖開關。
- [馬達設定](App/Motor/motor_config.h) 預設無刷 PWM，ENABLE_MOTORS 為 0。先拆槳、斷開動力電源再做台架檢查。原有 PID 尚未針對這台新機驗證。
- [四合一電變接線圖](Wiring/Brushless_4in1.png) · [ELRS 接線圖](Wiring/ELRS_CRSF.png) · [供電與共地](Wiring/Power_GND.png) · [專案說明](README.md)