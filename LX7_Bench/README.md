# LX7 PLA 靜態試裝

[共用 Keil 專案](../BlueBird.uvprojx) · [BOM](BOM.md) · [機架](LX7_PLA_Frame.3mf) · [上板](LX7_PLA_DISCO_Top.3mf) · [原始模型](LX7_Drone_Frame.3mf)

在根目錄開啟 Keil 專案並執行 Rebuild。Keil 產生 [BlueBird.hex](../MDK-ARM/Objects/BlueBird.hex)，根目錄的 build.cmd 產生 [GCC 版本](../build/BlueBird.hex)。

馬達輸出的唯一編譯開關是 [ENABLE_MOTORS](../Driver/Motor/motor_config.h)，預設為 0。模型只供靜態試裝，不接動力系統。

[接收器設定](../Driver/receiver_config.h) · [接線圖](../Wiring/ELRS_CRSF.png) · [共用說明](../README.md)

LCD 開機顯示 BOOT。若未接感測器會顯示 MPUERR。校正時顯示 CAL，等待接收器時顯示 NO RC，收到有效訊號後顯示 READY，邏輯解鎖後顯示 TEST，曾連線後失聯顯示 LOST。尚未實板驗證。
