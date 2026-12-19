# RAV4 ARS510 · comma 3X experimental installer
Parked bench testing only. No on-device startup, vehicle replay, braking or collision system validation. Do not rely on this build on public roads.
The launcher downloads pinned upstream source into runtime/ on first boot, fetches submodules and standard model assets, applies the ACC profile, verifies 19 files, then runs upstream's launcher. Requires Wi-Fi and free storage. No automatic upgrade path for this pinned build is promised. Restore official software with openpilot.comma.ai via normal device setup.
- https://github.com/commaai/openpilot/commit/5df3948e31e94c423a7402d06a19d7c3cf64383d
- https://github.com/commaai/opendbc/tree/66b4002800e30b0ca28f91f73e7dd872da147c76
- https://github.com/ds-sebastian/ars510-radar/tree/b61481a1d9984f193f362f6fafbcf43a407f81e9
Patch generated with the ARS510 project's install.py --profile acc. See LICENSE-ARS510 and LICENSE-opendbc. Driver monitoring unchanged. Toyota Panda diagnostic permissions extended for this experimental build.

## Enhanced BSM lab
Adapted from dimpleliang/openpilot ars510-dev (sunnypilot/opendbc #502, arne182 and rav4kumar). Only RAV4 TSS2 2022 and 2023 platforms with factory BSM detected. D or Sport only, including standstill. Requests diagnostic sessions on both sides and polls each at 5 Hz. Exit requested on loss of valid CAN or leaving these forward gears. No guarantees of ECU acknowledgement, camera availability, stock rear cross traffic alert or fault recovery. Original low-speed mode assumed aftermarket 360 camera. Never test around moving traffic. This branch changes the Toyota diagnostic allowlist for six specific BSM messages on flagged vehicles. Not tested on 3X. No steering or brake tuning changes.
For workstation testing, run test_bsm.py with PYTHONPATH pointing to the patched opendbc_repo. Frames are synthetic. The ARS510 decoder and BSM are separate inputs.

## 台灣國道提醒與首次啟動設定
首次啟動會套用公制和繁體中文一次，之後可在設定中變更。國道提醒沿用 ars510-dev 0c00c941 的路段資料、事件篩選和中文語音。每 60 秒讀取 https://tisvcloud.freeway.gov.tw/history/motc20/LiveEvents.xml ，在車機上核對 GPS、里程與方向。連續定位且曾在該路段達 60 km/h 才開始提示。資料過期 5 分鐘停止使用。主要提醒前方 3 公里內事件，首次提示時距離至少 1.5 公里且資料夠新才於 1 公里內再播報。施工僅顯示文字。無 TDX 快速公路服務。原警示音優先。網路、定位、路況資料可能延遲或缺漏。沒有提示不代表路況正常。

## ARS510 多目標觀察
空心菱形表示物件清單中的候選目標，沒有車種分類。落在模型左右車道線之間的目標視為本車道，畫成紅色；其餘畫成青色。某一側車道線信心不足時（標線磨損，或路緣只有紅線），該側改用模型的道路邊緣（須落在本車道邊界的合理位置），再不行則以另一側加上最近量到的車道寬度推算；兩側都沒有時以預測路徑為中心。兩側邊界間距不在 2.5–4.5 m 時視為無效。這些額外目標只進入畫面與本機分析紀錄，沒有送給駕駛模型或控制器。每幀最多 8 個，限 5–120 m、左右 9 m 內、至少 20 個週期、存在度至少 90%、已量測且未標成對向。資料超過 250 ms 即隱藏。沒有標記也可能是匯流排或狀態資料不足。未經 3X 實機、CPU 負載與道路驗證。

每秒約 8–10 筆保存在 /data/ars510_observer/tracks.jsonl 和 .1 至 .3，總量約 32 MiB。無影像、座標、VIN，自訂紀錄沒有上傳程式。空檔案 /data/ars510_log_off 可停止新紀錄，/data/ars510_observer_off 同時關閉觀察畫面。移除後下次啟動恢復。
在電腦上對包含上述紀錄的目錄執行 python3 compare_radar.py DIRECTORY。時間以開機後秒數計，session 表示工作階段開始時間（Unix ns）。speed 為自車 m/s。objects 依序為 ID、前距 m、左偏 m、相對速度 m/s、週期年齡、存在度、實測旗標、對向旗標。vision 為模型前兩個前車假設（雷達座標前距、左偏、機率），acc 為 ACC 原始前車，fused 為融合後前車及是否使用雷達。age 是相對於物件清單的模型、融合及 ACC 資料時間差（秒）。null 可能表示資料不齊或過期。
配對統計只比較同時段的 ACC 與視覺前車，排除時間相差超過 100 ms 的樣本。以信心 > 0.5、側向差 < 1.5 m、縱向差 < max(5 m, 25%) 篩選。配對僅供分析，不能當成物件真值、模型漏判率或煞車依據。

## 行駛警示與通知中文化
介面語言為繁體中文時，行駛中的警示（變換車道、接手控制、校正等）與熄火時的通知會顯示中文。只改畫面顯示，selfdrived 發出的原文與行車紀錄維持英文。對照表在 app_zh-CHT.po，沒有對照的文字照原文顯示。只涵蓋 3X 介面，未經實機驗證。
openpilot 內附的繁體中文字型只含原廠介面用到的 449 個字，缺的字會顯示成問號，因此安裝時會換成 twassets/NotoSansCJKtc-Regular.otf（Noto Sans CJK TC 的子集，授權見 LICENSE-NotoSansCJK）。之後新增中文字串時，字必須同時出現在 app_zh-CHT.po 並重新製作這個字型。

## 遠方慢車提前減速（預設關閉）
開發人員設定頁的「遠方慢車提前減速」（參數 ArsFarLead）開啟後，縱向規劃在原廠結果之後多跑兩條規則，來源是 ars510-dev 的 far_early 與 far_vision，常數沿用該分支以行車紀錄調出的數值。只在 openpilot 縱向控制啟用、且駕駛沒有自己控制車速時作用。plannerd 每秒讀一次參數，行駛中切換也有效。

- far_early：前車在 50–70 m 以外、接近時間 5–7 秒以上且比本車慢時，提前收油並輕微減速，上限 −0.8 m/s²（僅鏡頭前車為 −0.4）。
- far_vision：只有鏡頭看到的遠方慢速或靜止前車（速度估計低於 8 m/s、30 m 以外），所需減速度連續 1 秒達 0.8 m/s² 以上時，至少以該值的 0.9 倍減速，上限 −2.0 m/s²。

兩條規則都只會讓加速度變小，不會讓煞車變輕；程式出錯時回到原廠結果並停用到下次啟動。不處理鏡頭尚未確認的雷達目標：radard 要等鏡頭模型回報前車才會發布前車，高速時遠方的靜止車輛仍要等鏡頭看到才有反應。尚未在這個分支的模型上實車驗證。

## 停車監視（第一階段，預設關閉）
開發人員設定頁的「停車監視」（參數 ArsSentry）開啟後，`system/sentryd.py` 在兩種情況下每秒看一次廣角前鏡頭與車內鏡頭：

- 發動中排入 P 檔（鏡頭本來就開著）：停在 P 檔期間持續進行。
- 熄火後 30 分鐘：這段時間鏡頭維持開啟，並暫停熄火省電模式；發動、電瓶低於 12.0 V 或裝置過熱時提前結束。

畫面有變化時存一張 1/4 大小的 PNG，另外每分鐘固定存一張，並在 `events.csv` 每秒記一行（畫面變動比例、前鏡頭紅色比例、駕駛監控模型的左右人臉機率）。資料放在 `/data/media/0/sentry/<開始時間>[-P]/`，每次上限 250 MB，總量超過 2 GB 時刪除最舊的。

前鏡頭畫面有變化時另外連拍 15 張（間隔 0.2 秒、灰階、1/2 大小，同一鏡頭至少間隔 20 秒，最多佔每次上限的六成），用來之後依閃爍節奏判斷警示燈，不依賴燈的顏色。

這一階段只記錄，不辨識也不通知，用途是取得實際畫面來調整第二階段（前方紅色車輛、有人靠近車窗）。尚未實車驗證：熄火狀態下鏡頭的啟動與 30 分鐘後的關閉需要在車上確認。

## 切入預測標記（僅顯示，預設關閉）
設定 → 開發人員 →「切入預測標記」。開啟後，雷達觀察程式會對旁邊車道、靠近我車道的每一台車計算「3 秒內切入」的分數，分數 0.95 以上並維持 0.25 秒、且車速 60 km/h 以上時，行車畫面在該車位置多畫一個大的黃色菱形（半徑 46 px；雷達標記本車道紅色 18 px、其他車道青色 28 px。這些大小與黃色的顏色都在 `overlay/.../ars510_cutin_ui.py` 開頭的常數，修改不需要補丁）。**只是畫面標記，不會影響油門、煞車或方向盤。**

- 分數來自 300 棵小型決策樹（`ars510_cutin_model.npz`，206 KB），以這台車自己的 163 小時行車記錄訓練；裝置上以純 Python 計算，不需額外套件。
- 以沒有參與訓練的路線（3,746 段、約 62 小時）重播這個模組的結果：共 109 次標記，51% 之後該車確實切入並留在我車道，另有 34% 該車靠到距我的路徑 1.3 m 內但沒有留下，15%（16 次）什麼都沒發生。這些路線上 151 次真實切入中標記到 55 次（36%），中位數比跨線早 1.1 秒、比 openpilot 把它當成前車早 1.7 秒。
- 訓練資料來自 sunnypilot 分支的行車模型；本分支模型的路徑與車道線是否有差異尚未比對，實車的準確度要以畫面觀察為準。
- 預測失敗或模型檔讀不到時只會停用預測，雷達標記照常顯示。

## 轉向訊號提示（測試版，僅顯示，預設關閉）
設定 → 開發人員 →「轉向訊號提示（測試）」。開啟後，雷達追蹤中的車輛（汽車 6～95 m、機車 5～40 m；自己車道的前車與左右各約兩個車道內、離行駛路徑 6 m 以內，最近的 6 台）被判定打方向燈時，在它的菱形旁、朝方向燈那一側畫一個 84 px 長的綠色箭頭（左燈畫在左邊並指向左），每秒閃 2 次，最後一次判定後保留 1.5 秒。**只顯示，不影響油門、煞車或方向盤。**

**只在 2026-12-18 這一天的行車記錄上驗證過，尚未在其他行程確認。**

- 判斷方式（`ars510_turn.py`）：不是看單張畫面，而是看同一個位置的小亮點有沒有以方向燈的節奏亮滅。每台車每張畫面（每秒 20 張）取一次樣；單側出現一次夠強的亮起就先畫箭頭（保留 1.0 秒）；同一側在 0.48～1.05 秒後再亮一次、亮滅各約一半算「確認」（保留 1.5 秒）。兩側同時閃視為雙閃，不畫。第一次亮起就顯示的依據（第 7 版）：錄影中 154 次確認的方向燈有 112 次（73%）在第一下就報出，約在燈亮起後 0.15 秒；之後沒確認的第一閃抽看 28 次，至少 20 次是真的方向燈，沒有左右相反，其餘多半在圖上看不清楚。
- 汽車：先由車尾的對稱性和一對紅色尾燈找出車身範圍，只接受範圍內的亮點，旁車的燈不算。機車：以中間的紅色尾燈為基準，看橘燈在它的左或右。
- 走哪一種方法由雷達自己的目標分類決定（汽車、大型車、兩輪車、行人）：行人不處理；大型車（公車、貨車）用燈位較高較寬的專用設定——在 311 段大型車追蹤上它和汽車設定只有 4 段不同，全是真的在打燈的公車。分類資料由切入預測順帶寫出（`/dev/shm/ars510_classes.json`），所以**「切入預測標記」要同時開啟才認得出機車**；沒有分類資料時一律當汽車處理。
- 畫面取樣（`ars510_patch.py`；第 3 版起汽車的兩張圖改由內附的 C 小程式產生，車機第一次使用時在背景以自己的編譯器編到 `/data/ars510_cache`，載入時先自我核對，輸出與 numpy 版逐位元組相同；編譯或載入失敗、或設 `ARS510_PATCH_C=0`，就用原本的 numpy 版。`turn_log.jsonl` 的狀態列 `pic` 欄會寫 c／numpy／building）：汽車取 2.8 × 1.4 m 縮成 96×48，另取 3.5 × 1.63 m 的亮燈強度 120×56（縮圖前每格保留最亮兩點的平均，遠處的小燈不會被平均掉）；機車取 1.4 m 見方 128×128。
- 人工看圖核對的結果（同一批資料，方法也是在這批資料上調整的）：國道汽車 32 次真燈號保留 31、5 次誤判全部排除；市區汽車 19 保留 17、7 次誤判全部排除；機車 11 保留 10、16 台沒打燈的全部沒報；沒有判錯邊。以裝置實際的程式重跑 32 段行車記錄：預期的 41 次顯示出 36 次，沒有多報、沒有左右相反；機車 10 台顯示 6 台。
- 第 12 版（汽車與大型車）：畫箭頭前多一道複查——亮點必須落在這台車自己的尾燈高度、且在車身範圍內（避免把旁邊車的方向燈算到前車頭上）；像煞車的亮起要等它再熄掉才算。另加一個較慢的節奏判斷，用兩三次閃爍找出昏暗、強光或遠處的方向燈。驗證資料擴大為同一天 334 分鐘內所有被追蹤的車（含同車道前車，共 615 分鐘車輛畫面）、1,190 筆逐一標註的事件：畫出的箭頭「是真的／不是」由 286／45 變為 317／11；沒有拿來調整的那一半標註上由 98／20 變為 110／10。原本畫得出、這一版畫不出的真方向燈有 16 個，新畫出的有 40 個。標註多數由另一個模型看圖完成，我抽查過約一成。
- 第 14 版：第 13 版（未上線）在正前方 6～9 m 的前車恆亮煞車燈上誤畫了兩次箭頭——畫面晃動時，恆亮的紅燈顏色會短暫越過黃色門檻。現在汽車的每個箭頭還要多一項證據：直接在原始畫面量那一角的亮度，必須出現恆亮狀態沒有的光，而且另一角與第三煞車燈維持原樣。把恆亮尾燈的畫面每張隨機平移 ±3 px、亮度乘 0.9～1.1，2,054 次測試沒有畫出任何箭頭（第 12 版 11 次）。同時多找到一些昏暗、位置很低或被煞車燈蓋住的方向燈。1,200 筆標註事件上「是真的／不是」由 317／11 變為 337／10；沒有拿來調整的那一半由 110／10 變為 114／9；沒有失去原本畫得出的真方向燈。
- 觀察範圍（記錄程式第 6 版）：原本只看左右鄰車道（離行駛路徑 1.2～3.4 m）最近的 4 台，同車道前車與更外側車道的方向燈不會顯示；實際開車時看起來像漏掉。現在開啟顯示時改為離行駛路徑 6 m 以內最近的 6 台，含同車道前車。偵測器（第 14 版）就是在這個範圍的資料上驗證的。運算超過預算時仍會自動減少觀察的車數。`turn_log.jsonl` 每筆箭頭最後多一欄：該車離行駛路徑的距離（公尺，左正右負）。
- 第 18 版：記住每一側「恆亮的紅燈區」，只要紅燈區旁邊出現新的黃光或亮點就算證據，所以邊煞車邊打方向燈（煞車燈本身已經飽和）也認得出來；畫面短暫缺幾張時視為「不知道」而不是「燈滅了」。標註結果與第 14 版相同（箭頭「是真的／不是」337／10；未參與調整的那一半 114／9），多找到一個真方向燈；雷達看到的「有打燈的變換車道」由 98 增為 101（共 111）；加入 ±1 像素值雜訊時判斷的變動沒有變多（59 對 61）；恆亮尾燈加晃動的測試仍然沒有箭頭。
- 車機上的運算時間（記錄程式第 7 版、切圖第 2 版）：12/19 的實車紀錄顯示，車機的小核心上一台近距離的車每張畫面要 24 毫秒（電腦上只要 1 毫秒），舊的保護機制因此在開機一分鐘內把觀察車數降到 1 台且不再回升，超過 36 毫秒還會整個停掉——實際上整趟只看最近的一台車。現在：切圖改用整數運算與較少的取樣點（車機實測燈光圖 17→3 毫秒、車身圖 4→2 毫秒，每台車合計約 9 毫秒）；每張畫面的預算改為 30 毫秒（畫面每 50 毫秒一張）；觀察車數每 5 秒依實際耗時增減，從 2 台起步；單獨一台就超過三倍預算時暫停 10 秒再恢復，不再永久停止。新切圖在 60 段影片上用同一個偵測器重新比對過：無偏抽樣的方向燈片段畫出 30／40（舊切圖 28、調整用的原始畫面 29），已標註事件 140／147（舊 138），誤顯示 3（舊 5）。
- 已知限制：夜間樣本很少；等紅燈時靜止的機車雷達常歸為行人，除非停下前已被認出是機車，否則看不到；紅色的方向燈未處理。
- 運算上限：每張畫面平均超過 12 ms 就減少觀察的車數（先留最近的），只剩 1 台仍超過 36 ms 就停用並記錄；出錯也只停用辨識，影像記錄照常。Mac 上實測平均約 1 ms，車機尚未量測。
- 檢查用的記錄：「左右車道影像記錄」同時開啟時，每次畫出箭頭都會存一段 `<時間>_turn.npz`（亮起前 2.5 秒到後 2.0 秒，每 8 秒最多一段、同一台車 10 秒一段），並在同一天的資料夾寫一行到 `turn_log.jsonl`（時間、距離、左右、第一閃或確認、汽車或機車；每分鐘另有一行運算耗時與觀察車數）。開完車取回 `lampcap` 資料夾就能逐一核對箭頭對不對。
- 圖示讀取 `/dev/shm/ars510_turn.json`；大小、顏色、閃爍頻率是 `overlay/.../ars510_cutin_ui.py` 開頭的常數，距離與運算上限是 `overlay/.../ars510_lampcap.py` 裡 `TURN_`、`SCOOTER_` 開頭的常數。

## 左右車道影像記錄（為方向燈辨識收集資料，預設關閉）
設定 → 開發人員 →「左右車道影像記錄」。開啟後，行駛中會保留雷達看到的旁邊車道車輛（最多 4 台）最近 4 秒的**原始解析度**前鏡頭小圖（384×192），在兩種情況寫成檔案：

- `cross`：該車靠到距我的路徑 1.3 m 內（切入）。存事件前最多 4 秒到事件後 0.5 秒。
- `control`：一直留在自己車道的車，每 60 秒存一次，當作對照。

**只記錄，不影響油門、煞車、方向盤或畫面。** 自己沒打方向燈時才會產生事件；第 3 版起沒有車速限制，市區、機車都會記錄（雷達追蹤到的行人也會被存下來）。

- 位置：`/data/media/0/lampcap/<日期>/<時間>_<cross|control>.npz`，每個約 6～10 MB。總量上限 16 GB（約 1,600 段；市區實測約每分鐘 2～3 段、每小時約 1.3 GB），超過時刪最舊的；剩餘空間低於 3 GB 時不寫入。
- 用途：低解析度預覽影片上方向燈只有幾個像素，只有夜間偵測得到（夜間 30 m 內 55～80%，白天 0～5%）。原始畫面細 3.7 倍，要用它做白天可用的偵測器，並量出「打燈但沒切入」的比例。
- 以錄好的行車記錄重播這個模組（影像用預覽影片放大代替）：159 段裡 61 次真實切入抓到 43 次（70%），其餘多半是那台車在切入前幾秒還不在雷達的顯示清單裡。連續 40 分鐘、60 km 的國道路段產生 9 個 cross、9 個 control，約 246 MB/小時。
- 第 2 版（依外部設計審查修正）：20 m 內改存「2×2 平均」的半解析度畫面而不是跳點取樣，並在 19／22 m 之間加遲滯，避免車子大小來回跳動；每張另存「相對我路徑的有號橫向距離」（左正右負）與相機影格編號；對照車改為隨機挑選；雷達物件的配對改用預測距離、成本最低者優先。
- 取回檔案：`scp -r comma@<裝置 IP>:/data/media/0/lampcap ~/Downloads/`。
- 實作在 `overlay/.../system/ars510_lampcap.py`，以 `sentryd` 行程內的一條執行緒執行（另開行程要改原廠的行程清單）。出錯只會停止收集，不影響停車監視。

## 結構：自有檔案與掛接（升級官方版本時先看這裡）
這個分支新增的功能分成兩部分交付：

- `overlay/`：我們自己的檔案，路徑與安裝後相同，開機時原樣複製過去並以 `overlay.sha256` 驗證。修改這些檔案不需要補丁，也不需要為已安裝的版本寫升級步驟。目前有 `selfdrive/controls/lib/ars510_far_rules.py`、`system/sentryd.py`、`selfdrive/ui/layouts/settings/ars510_settings.py`、`common/ars510_options.py`、`selfdrive/car/ars510_cutin.py` 與其模型檔、`selfdrive/ui/onroad/ars510_cutin_ui.py`、`system/ars510_lampcap.py`、`system/ars510_turnnet.py` 與其權重檔。
- `hooks.patch`：在官方檔案裡加的少數幾行，作用只是呼叫上面的檔案，以 `hooks.sha256` 驗證。涉及五個檔案：`common/params_keys.h`（參數鍵）、`selfdrive/controls/lib/longitudinal_planner.py`（呼叫遠距規則）、`selfdrive/ui/layouts/settings/developer.py`（列出開關）、`system/hardware/hardwared.py`（停車監視期間不進省電）、`system/manager/process_config.py`（註冊 sentryd 與鏡頭條件）。

新增一個開關：在 `overlay/.../ars510_settings.py` 的 `OPTIONS` 加一行即可。這類開關全部存在同一個參數 `ArsOptions`（JSON），以 `common/ars510_options.py` 的 `get_option()` 讀取，不需要再改 `params_keys.h` 或任何補丁。（`TOGGLES` 是較早、各自有參數鍵的開關。）

升級到新的官方版本時，`overlay/` 可以原樣沿用，需要重做的是 `hooks.patch` 與其餘仍以補丁交付的部分（ARS510、台灣在地化、選車、雷達標記、警示中文化、更新器），並重新產生各 `.sha256`。`hooks-from-farlead.patch` 與 `hooks-from-sentry.patch` 只用來把 16108d9、f3f1e5d、a19924a 這三個已安裝版本轉到新結構，之後的版本可以移除。`hooks-options-upgrade.patch`、`observer-cutin-upgrade.patch` 把 5a6575f 轉到 aff97b4，`observer-mark-upgrade.patch` 把 aff97b4 轉到 07e4b01，`observer-size-upgrade.patch` 再轉到目前版本。
