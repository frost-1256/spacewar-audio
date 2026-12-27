# TFA9873 / I2C2 / PRI_MI2S ハードウェア仕様（Nothing Phone (1), SM7325）

すべて静的解析の結果です。実機での確認は一つもしていません。確度は次の記号で示します。

- **[確認]** バイナリ、DTS、DSDT、設定ファイルから直接読み取った値
- **[推定]** 上の事実からの推論
- **[不明]** 手元の材料では決められない項目

## 1. 先に読むべき結論

| 項目 | 結論 |
|---|---|
| チップ | TFA9873 N1B0 ×2。revision（reg `0x03`）は **`0x0B73`**。`0x0073` / `0x0173` ではない |
| 音声形式 | 標準 I2S、48 kHz、**32 bit × 2 スロット、BCLK 64 fs = 3.072 MHz**。SoC がマスター |
| 左右 | `0x34` = スロット 0（左）= 上側・受話口。`0x35` = スロット 1（右）= 下側 |
| 再生データ線 | **SD1（GPIO99）**。SD0（GPIO98）はアンプから SoC への電流センス |
| リセット | GPIO101。**High でリセット**。High 10 ms → Low 10 ms、動作中は Low |
| TLMM | ピンレジスタは `0x0F000000` ではなく **`0x0F100000 + 0x1000 × n`** |
| I2C バス | `BSRC_I2CR.bin` は `\_SB.I2C3`（GPIO8/9、`gcc_qupv3_wrap0_s2_clk`）を**すでに含む** |
| `qci2c7325` | **無リスクではない**。有効にすると WHEA `0x124` で落ちた実績があり、現行運用は `Start=4`（§5.3） |
| スピーカー保護 | stock は ADSP 側の処理に依存する。保護なしで大音量を出すとスピーカーを壊すおそれがある（§3.7） |

AFE 側の設定（別担当）に必要な値: ポート `PRIMARY_MI2S_RX`、`channel_mode` = `AFE_PORT_I2S_SD1`（`0x2`）、2 ch、32 bit、48 kHz、内部 WS（SoC マスター）。

## 2. 出典

| 略号 | 材料 |
|---|---|
| CNT | `stock-rom/vx/firmware/tfa98xx.cnt`（3,745 bytes、CRC32 `0x8E4AE995` 一致） |
| KO | `stock-rom/vx/lib/modules/tfa98xx_dlkm.ko` の逆アセンブル（v6.7.6） |
| MIX / PLT | `mixer_paths_yupikqrd.xml` / `audio_platform_info_yupikqrd.xml`（sku_yupik） |
| DTS | `silicium/review-audio-spec/spacewar.dts` |
| LOS | `silicium/los-kernel-full`（LineageOS カーネル） |
| BSRC | `silicium/woa-kodiak/Drivers/SOC/I2C/BSRC_I2CR.bin` |
| Q2C | `silicium/review-qci2c/report_qci2c.md` |
| PMOS | `silicium/opus-session/report_speaker_pmos.md`（近 mainline 実装の調査） |

実装の由来について（リバースエンジニアリングに基づく独自 OSS 実装）: 動作順序は KO の逆アセンブル、値は CNT から得ました。ビットフィールドの**名称と説明**だけは、LOS にある GPL-2.0 のヘッダ `tfa9873_tfafieldnames_B0.h` を参照しました。ヘッダと GPL のドライバソース（`tfa98xx.c`、`tfa_dsp.c` など）のコードは使っていません。ドライバソースは開いていません。

## 3. TFA9873

### 3.1 I2C [確認]

- レジスタアドレス 8 bit、値 16 bit（KO の `regmap_config`: `reg_bits=8`、`val_bits=16`）。
- バイト順の指定はなく、I2C の regmap は既定で **ビッグエンディアン（MSB が先）**。
- 書き込み: `addr+W, reg, MSB, LSB`。読み出し: `addr+W, reg, RESTART, addr+R, MSB, LSB`。
- stock は失敗時に 5 ms 間隔で最大 50 回再試行する。
- バス速度は stock が 400 kHz（DTS に指定がなく、`i2c-msm-geni` の既定値）。

ビットフィールドの符号化は `reg[15:8] | 最下位ビット[7:4] | 幅-1[3:0]` です。

### 3.2 デバイス共通設定 [確認: CNT]

全 25 項目。`0x34` と `0x35` で違うのは太字の 4 項目だけです。

| BF | レジスタ | 名称 | `0x34`（P） | `0x35`（S） | 意味 |
|---|---|---|---:|---:|---|
| `20C3` | `0x20[15:12]` | TDMNBCK | 2 | 2 | BCLK 64 fs |
| `2144` | `0x21[8:4]` | TDMSLLN | 31 | 31 | スロット長 32 bit |
| `2224` | `0x22[6:2]` | TDMSSIZE | 31 | 31 | サンプル長 32 bit |
| `2013` | `0x20[4:1]` | TDMSLOTS | 1 | 1 | 2 スロット |
| `2330` | `0x23[3]` | TDMCSE | 1 | 1 | 電流センスの送出 有効 |
| `2340` | `0x23[4]` | TDMVSE | 0 | 0 | 電圧センスの送出 無効 |
| **`2603`** | `0x26[3:0]` | TDMSPKS | **0** | **1** | **再生するスロット** |
| **`2643`** | `0x26[7:4]` | TDMDCS | **1** | **0** | sink 1 のスロット |
| **`26C3`** | `0x26[15:12]` | TDMCSS | **0** | **1** | 電流センスを出すスロット |
| **`2703`** | `0x27[3:0]` | TDMVSS | **1** | **0** | 電圧センスのスロット |
| `6802` | `0x68[2:0]` | TDMSRCMAP | 3 | 3 | センス出力の割り当て |
| `6831` | `0x68[4:3]` | TDMSRCAS | 1 | 1 | センス値 A |
| `6851` | `0x68[6:5]` | TDMSRCBS | 2 | 2 | センス値 B |
| `0203` | `0x02[3:0]` | AUDFS | 8 | 8 | 48 kHz |
| `6F50` | `0x6F[5]` | ENCURCOMP | 0 | 0 | 電流センス補償 無効 |
| `8510` | `0x85[1]` | cs_classd_tran_skip | 0 | 0 | |
| `54A1` | `0x54[11:10]` | ref_amp_irefdist | 3 | 3 | アンプ OCP の基準電流 |
| `7371` | `0x73[8:7]` | ref_bst_irefdist | 3 | 3 | ブースト OCP の基準電流 |
| `F910` | `0xF9[1]` | mtp_pll_lut_sel | 1 | 1 | PLL テーブル選択 |
| `5F63` | `0x5F[9:6]` | TDMSPKG | 6 | 6 | チャネル 0 のゲイン（§3.6） |
| `7444` | `0x74[8:4]` | DCTRIP | 11 | 11 | ブースト 1 段目のしきい値 |
| `7584` | `0x75[12:8]` | DCTRIPT | 16 | 16 | ブースト追従のしきい値 |
| `7695` | `0x76[14:9]` | DCVOS | 46 | 46 | ブースト 2 段目の電圧 |
| `7003` | `0x70[3:0]` | DCMCC | 10 | 10 | コイル最大電流 |
| `71C1` | `0x71[13:12]` | bst_slope | 1 | 1 | ブーストの傾き |

この後に `TFA9873N1B0_dummy.patch` がありますが、中身のない 42 バイトのダミーです。DSP パッチは不要です。

### 3.3 プロファイル [確認: CNT]

「入る」は切り替え先で書く値、「出る」は次のプロファイルに移る前に書き戻す値です。両チップで共通です。

| BF | 名称 | speaker 入る | 出る | receiver 入る | 出る | Powerdown_All 入る | 出る |
|---|---|---:|---:|---:|---:|---:|---:|
| `0000` | PWDN | | | | | 1 | |
| `0030` | AMPE | | | | | | 0 |
| `0040` | DCA（ブースト） | **1** | 0 | **0** | 0 | | 0 |
| `0203` | AUDFS | 8 | | 8 | | | |
| `0240` | INPLEV | | | **1** | 0 | | |
| `0255` | FRACTDEL | 49 | | 49 | | 49 | |
| `5900` | PWMFREQ | | | **0** | 1 | | |
| `5F63` | TDMSPKG | | | **15** | 6 | | |
| `60E1` | IPM | 0 | 0 | 0 | 0 | | |
| `62E1` | LNMODE | 0 | 0 | **3** | 0 | | |
| `64E1` | LPM1MODE | 0 | 0 | 0 | 0 | | |
| `B190` | TROS | 0 | | 0 | | | |

4 番目の `calibrate.cal` は ADSP 向けメッセージ 4 個を伴う工場校正用で、使いません。

チップの使い分け（MIX と KO `tfa98xx_set_stereo_ctl`）[確認]:

| 用途 | `TFA_CHIP_SELECTOR` | 動くチップ | プロファイル |
|---|---:|---|---|
| `speaker` | 0 | 両方 | speaker |
| `handset` / `voice-handset` / `at-receiver` | 1 | `0x34` のみ | receiver |
| `at-speaker1` | 1 | `0x34` のみ | speaker |
| `at-speaker2` | 2 | `0x35` のみ | speaker |

受話口が selector 1 を使うので、`0x34` が上側スピーカーです。PMOS の DTS も `0x34` を EAR、`0x35` を SPK としています。

### 3.4 I2S の極性

- [確認] MIX は `PRIM_MI2S_RX Format=S32_LE`、`Channels=Two`。PLT のスピーカーは `bit_width=24`（32 bit の枠に 24 bit の中身）。
- [確認] `tfa98xx_set_fmt` は I2S 形式の CBS_CFS（コーデックがスレーブ）だけを受け付ける。
- [確認] CNT も KO も、`TDMCLINV`（`0x20[6]`）、`TDMFSLN`（`0x20[10:7]`）、`TDMFSPOL`（`0x20[11]`）、`TDMDEL`（`0x21[14]`）、`TDME`（`0x20[0]`）、`TDMSPKE`（`0x23[0]`）を書かない。
- [推定] stock はこのままで鳴るので、POR 値が標準 I2S（WS Low = 左 = スロット 0、データは WS の 1 BCLK 後、BCLK 立ち上がりで取り込み）に合っている。兄弟品 TFA9872 の POR は `0x20=0x2890`、`0x21=0xC1F1`、`0x23=0x0003` で、データ遅延 1 と sink 有効がこの推定と合う。

最初の実機試験では `ReadDiagnostics()` で `0x20..0x27` を読み、上の書かれないビットを記録してください。実装はこれらを書き換えません。

### 3.5 起動・停止手順 [確認: KO]

**ハードウェアリセット**（`tfa98xx_i2c_probe`）: `reset-polarity` プロパティがないため、既定の極性 1（High で有効）になります。DTS の flags `0` は使われません。

```
GPIO101 = High -> 10 ms -> Low -> 10 ms -> reg 0x03 を読む
```

DTS では `reset-gpio` を持つのは `0x34` だけです。PMOS の DTS は両方に同じ GPIO101 を書いているので、共有配線と考えます [推定]。

**レジスタ初期化**（`tfaRunStartup`、`tfa9873_specific`）:

| 順 | 内容 |
|---:|---|
| 1 | `0x00 = 0x0002`（I2CR、自動で 0 に戻る） |
| 2 | `0x0F = 0x5A6B`（隠しレジスタの解放） |
| 3 | `0xA0 = reg[0xFB] ^ 0x005A`（KEY1） |
| 4 | `0x0F = 0x5A6B`、`0xA1 = 0x005A`（KEY2）。TFA9873 では解放したままにする |
| 5 | rev `0x0B73` の固定値: `0x02=0x0628` `0x61=0x0183` `0x63=0x005A` `0x6F=0x0082` `0x70=0xA3EB` `0x73=0x0187` `0x83=0x071C` `0x85=0x0380` `0xD5=0x004D` |
| 6 | `FSSYNCEN`（`0x04[8]`）= 0 |
| 7 | §3.2 の 25 項目、続けて §3.3 の「入る」 |

KO は `0x0A73`（別の固定値表）と `0x1A73`（固定値なし）も受け付けますが、CNT は N1B 用なので、実装は `0x0B73` 以外を拒否します。

**電源投入**（`tfa_dev_set_state`、`tfa_cf_powerup`、`tfa9873_dsp_system_stable`）:

| 順 | 内容 |
|---:|---|
| 1 | BCLK と WS を先に動かす（下の注を参照） |
| 2 | `MANSCONF`（`0x01[2]`）= 1 |
| 3 | `PWDN`（`0x00[0]`）= 0 |
| 4 | `CLKS`（`0x10[6]`）= 1 を待つ。stock は起動時に待ち時間なしで約 50 回、プロファイル切り替え時に最大 10 回 × 10 ms 読む |
| 5 | `AMPE`（`0x00[3]`）= 1 |

- 注: `CLKS` はクロック安定の判定で、PLL の基準は既定で外部クロックです（`REFCKSEL`=0 を stock も確認する）。したがって **BCLK/WS がないと手順 4 は完了しません** [推定]。I2C の読み書き自体には音声クロックは要りません（probe はクロックなしで revision を読む）[確認]。
- 起動判定に使うのは `CLKS` だけです。`PLLS`（`0x11[6]`）、`SWS`（`0x11[13]`）、`AMPS`（`0x11[14]`）、`AREFS`（`0x11[15]`）は診断用です。
- `SBSL`（`0x00[5]`）は N1B0 のフィールド表になく、KO も起動時は書きません。
- KO の共通部は状態ビットを TFA9888 の配置（`SWS`=`0x10[10]`、`NOCLK`=`0x10[7]` など）で読みます。TFA9873 では別の意味なので、そのまま写してはいけません。

**停止**（`tfa_dev_stop`）: 音声を無音にする → `PWDN`=1 → `AMPE`=0 → BCLK/WS を止める。`PWDN` を先に書くのは、内部マネージャに出力を下げさせるためです [推定]。

**ミュート**: TFA9873 用の `set_mute` は何もしない関数です。stock はミュートで `tfa_dev_stop` を呼びます。PMOS は `AMPE` を使います。

実装が stock と違う点:

| 点 | 理由 |
|---|---|
| ソフトリセット直後に `PWDN`=1、`AMPE`=0 を書く | 設定途中で音を出さない |
| クロック待ちに失敗したら停止して `ClockTimeout` を返す | stock の起動処理は待ちの結果を確かめずに続行する |
| 停止時、`PWDN`=1 の後 `AREFS`=0 か `MANSTATE`=0 を最大約 100 ms 待ってから `AMPE`=0。時間切れでも `PWDN`=1 が読めれば正常とする | ポップ音の対策。stock はすぐに書く。`CLKS` は外部クロックに追従し、BCLK が動いている間は停止後も 1 のまま（2026-12-27 に実機で確認） |
| `PWDN`=0 と同じ書き込みで `AMPE`=0 にする | 実機の `pll` 試験で、`AMPE`=1 を書いていないのに `0x00`=`0x4208`（`AMPE`=1）が読めた。原因は不明 |
| `Powerdown_All` では電源を入れない | stock は一度起動してから止める |
| `0x90`（DSP reset）と `SBSL` を書かない | N1B0 のフィールド表にない |

### 3.6 音量・ゲイン

- **レジスタは `0x5F[9:6]`（TDMSPKG）**。`0x02` は音量ではなく、`AUDFS` / `INPLEV`（TDM の減衰）/ `FRACTDEL` です [確認]。
- **1 段あたりの dB 値と、値を増やしたときの向きは [不明]**。ヘッダの説明は "Total gain depending on INPLEV setting"、内部名は `ctrl_attr`（減衰を示す可能性がある）です。公開資料も検索しましたが、表は見つかりませんでした。
- stock は音量調整に使いません。値はプロファイルごとに固定（6 と 15）で、CNT に vstep はありません [確認]。
- したがって**音量は ADSP か PCM で調整してください**。`SetGainCode()` は stock と同じ値だけを受け付け、それ以外は `allowUnverified=true` が必要です。

### 3.7 安全上の注意

- KO は TFA9873 を「DSP なし」の品種として扱い、校正値を `send_tfa_cal_apr` で ADSP へ送ります。電流センスは GPIO98 経由で ADSP に戻ります [確認]。**温度と振幅の保護は ADSP 側にあり**、Epinephrine 側の経路では働きません [推定]。
- 最初の音出しは `Receiver` プロファイル（ブースト無効）で、デジタル −30 dBFS 程度から始めることを勧めます。
- `0xA2..0xA8` と `0xF0..0xFF`（`0xF9` を除く）は一度しか書けないメモリ（MTP）に関わるので、`WriteReg()` が拒否します。
- `0x10` の異常ビットは読むと消えます。診断は `ReadDiagnostics()` を使ってください。
- アンプの電源レール（VBAT / VDDD / VDDIO）は DTS に記述がなく [不明] です。I2C が応答しない場合の候補になります。

## 4. TLMM

### 4.1 レジスタ配置 [確認: LOS `pinctrl-yupik.c`、DSDT GIO0、`spacewar-ft3680/Gpio.c`]

- `CTL` = `0x0F100000 + 0x1000 × n`、`IO` = `CTL + 4`。`\_SB.GIO0` の `_CRS` も `0x0F100000`、長さ `0x300000`。
- DTS の `pinctrl@f000000` は `0x0F000000` 始まりですが、ピンはそこから `0x100000` 先です。

| CTL ビット | 内容 |
|---|---|
| `[1:0]` | pull: 0 なし、1 down、2 keeper、3 up |
| `[5:2]` | FUNC_SEL |
| `[8:6]` | 駆動力: mA / 2 − 1 |
| `[9]` | 出力許可 |

`IO[0]` は入力値、`IO[1]` は出力値です。

### 4.2 ピン一覧 [確認: LOS + DTS]

| GPIO | CTL アドレス | FUNC_SEL | 機能 | 動作時 | CTL 値 | スリープ時 |
|---:|---|---:|---|---|---|---|
| 8 | `0x0F108000` | 1 | `qup02`（I2C2 SDA） | 2 mA、pull-up | `0x007` | GPIO、pull なし |
| 9 | `0x0F109000` | 1 | `qup02`（I2C2 SCL） | 2 mA、pull-up | `0x007` | GPIO、pull なし |
| 96 | `0x0F160000` | 1 | `pri_mi2s`（MCLK） | **使わない** | — | — |
| 97 | `0x0F161000` | 1 | `mi2s0_sck` | 8 mA、pull なし | `0x2C4` | `0x001` |
| 98 | `0x0F162000` | 1 | `mi2s0_data0`（アンプ → SoC） | 8 mA、pull なし | `0x2C4` | `0x001` |
| 99 | `0x0F163000` | 1 | `mi2s0_data1`（SoC → アンプ） | 8 mA、pull なし | `0x2C4` | `0x001` |
| 100 | `0x0F164000` | 1 | `mi2s0_ws` | 8 mA、pull なし | `0x2C4` | `0x001` |
| 101 | `0x0F165000` | 0 | アンプのリセット | GPIO 出力 | pull と駆動力は維持 | — |

- GPIO101 の FUNC_SEL 1 は `mi2s2_sck` です。必ず 0 にします。
- stock の `msm_cdc_pinctrl_pri` は 97 / 100 / 98 / 99 だけを切り替えます。MCLK（96）は含まれず、アンプは BCLK から PLL を作ります。
- `0x2C4` の bit 9 は、stock の `output-high` 指定で立つものです。機能ピンのときの方向は機能ブロックが決めます。
- データ線の根拠: DTS の `msm-dai-q6-mi2s-prim-rx` は `qcom,msm-mi2s-lines = <0x02>`、`prim-tx` は `<0x01>`。LOS の定義で `0x02` は SD1、`0x01` は SD0。PMOS も `sd-lines = <1>`。

GPIO97..101 を ACPI の `_CRS` に載せないでください。タッチのピン（GPIO52..55）では、`_CRS` に載せたピンを PnP の再スキャン時に OS 側が別の設定に変える現象が起きています。`epi_tlmm_audio.hxx` で直接操作します。

## 5. I2C2（QUP0 SE2）

### 5.1 ハードウェア [確認]

| 項目 | 値 |
|---|---|
| MMIO | `0x00988000`、長さ `0x4000` |
| 割り込み | GIC SPI 603（`0x25B`）= GSI 635（**`0x27B`**）、Level、ActiveHigh |
| クロック | `gcc_qupv3_wrap0_s2_clk`、19.2 MHz |

### 5.2 `BSRC_I2CR.bin` [確認]

16 エントリすべてを復号しました。3 番目が `\_SB.I2C3` で、内容は上の表と §4.2 に完全に一致します。

```
D0: BUSARB QUP_0->EBI1 (153600000, 1666) / APPSS_PROC->QUP_0 (148000000, 50000000) / QUP_CORE_0 (5000, 3000)
    CLOCK  wrap0_core, wrap0_core_2x, wrap_0_m_ahb, wrap_0_s_ahb, wrap0_s2 (19200000 Hz)
    TLMMGPIO [8, 1, 1, 1, 3, 0] / [9, 1, 1, 1, 3, 0]
D3: 上記クロックの停止、BUSARB 0、GPIO8/9 は機能 0
```

- `qci2c7325.sys` は**名前ではなく `_UID` を番号として**エントリを選びます（Q2C）。`I2C3` の `_UID` は必ず `0x03` にします。
- `_STR` は `QUP_%d_SE_%d` として解析されるので、`"QUP_0_SE_2"` から変えないでください。
- このファイルを変える必要はありません。INF も `ACPI\QCOM0A10` のままです。
- `QGP0` は QUP0 全体の GPI DMA です。`qci2c7325` は開始時に GPI と DMA アダプタを開くので、`_DEP` に `PEP0`、`QGP0`、`MMU0` を入れます。

### 5.3 リスク: `qci2c7325` は無効運用中

`qci2c` を有効にすると **WHEA_UNCORRECTABLE_ERROR (0x124)** で落ちた実績があり、現在も `Start=4` です（Q2C、`spacewar-woa/docs/install.md`）。原因は実機で切り分けられていません。Q2C の仮説は次のとおりです。

1. `I2C2`（SE1）は ADSP / DP と共有のバスなのに、ドライバが無条件でレジスタを読み、約 2 秒後にクロックも止める。
2. `I2C4` / `I2C9` / `IC11` は stock で無効な SE なのに、触ってしまう。

`I2C3`（SE2）は stock が APPS から専有で使う SE で、どちらにも当てはまりません [確認]。そのため、他の 5 本を隠して `I2C3` だけを見せれば落ちない可能性が高いです [推定]。ただし未検証です。

### 5.4 直接 GENI を操作する代替案

可能ですが、既定の方法としては勧めません。未給電の SE や NoC を読むと、同じく WHEA `0x124` になります。ACPI の PEP 用パッケージや自作の PEP エントリで給電する方法は、タッチの電源で試して効かなかった記録があります（`silicium/review-pep-c`）。

使う場合は、SE のレジスタに触る前に、次の GCC レジスタ（常時給電）を**読んで**確認します [確認: LOS `gcc-yupik.c`、GCC ベース `0x00100000`]。

| アドレス | 内容 |
|---|---|
| `0x0011726C` | `wrap0_s2_clk` の状態。bit 31 = 1 なら停止中 |
| `0x00117004` / `0x00117008` | `m_ahb` / `s_ahb` の状態。同上 |
| `0x00152008` | 投票レジスタ。bit 6 `m_ahb`、7 `s_ahb`、8 `core`、9 `core_2x`、12 `s2`。`qcpep` と共有なので、読み書きが競合する |
| `0x00117270` | S2 の分周設定（RCG） |

クロックが動いていても、`APPSS_PROC -> QUP_0` の NoC 投票が要ります。これは読んで確認する方法がありません [不明]。

### 5.5 DSDT v37

`test/v34b-akat`（`e79386a`）に当てて `iasl` 20260930 でコンパイルし、エラー 0、警告は適用前と同じ 45 件でした。v35 / v36 のソースは手元に見つからなかったので、実際の最新版に当て直してください。

**(1) `Device (I2C4)` の直前に追加**

```asl
        Device (I2C3)
        {
            Name (_HID, "QCOM0A10")  // _HID: Hardware ID
            Alias (\_SB.PSUB, _SUB)
            Name (_UID, 0x03)  // _UID: Unique ID (also the BSRC_I2CR.bin entry number; do not change)
            Name (_DEP, Package (0x03)  // _DEP: Dependencies
            {
                \_SB.PEP0, 
                \_SB.QGP0, 
                \_SB.MMU0
            })
            Name (_CCA, Zero)  // _CCA: Cache Coherency Attribute
            Name (_STR, Unicode ("QUP_0_SE_2"))  // _STR: Description String (parsed by qci2c)
            Method (_CRS, 0, NotSerialized)  // _CRS: Current Resource Settings
            {
                Name (RBUF, ResourceTemplate ()
                {
                    Memory32Fixed (ReadWrite,
                        0x00988000,         // Address Base
                        0x00004000,         // Address Length
                        )
                    Interrupt (ResourceConsumer, Level, ActiveHigh, Exclusive, ,, )
                    {
                        0x0000027B,
                    }
                })
                Return (RBUF) /* \_SB_.I2C3._CRS.RBUF */
            }
        }

        Device (AMP0)
        {
            Name (_HID, "AKAT0002")  // _HID: Hardware ID
            Alias (\_SB.PSUB, _SUB)
            Name (_UID, Zero)  // _UID: Unique ID
            Name (_DEP, Package (0x02)  // _DEP: Dependencies
            {
                \_SB.PEP0, 
                \_SB.I2C3
            })
            Name (_STR, Unicode ("TFA9873 Speaker Amplifiers"))  // _STR: Description String
            Method (_CRS, 0, NotSerialized)  // _CRS: Current Resource Settings
            {
                Name (RBUF, ResourceTemplate ()
                {
                    /* V1 macro on purpose: SerialBus RevisionID 1, as for BTH0 and TSC1. */
                    I2cSerialBus (0x0034, ControllerInitiated, 0x00061A80,
                        AddressingMode7Bit, "\\_SB.I2C3",
                        0x00, ResourceConsumer, ,
                        )
                    I2cSerialBus (0x0035, ControllerInitiated, 0x00061A80,
                        AddressingMode7Bit, "\\_SB.I2C3",
                        0x00, ResourceConsumer, ,
                        )
                })
                Return (RBUF) /* \_SB_.AMP0._CRS.RBUF */
            }
        }
```

`_HID` の `AKAT0002` は仮の名前です（`akatsuki` 内で未使用）。音声ドライバの INF と合わせてください。

**(2) `I2C2`、`I2C4`、`I2C9`、`IC10`、`IC11` の各 `_CRS` の前に追加**

```asl
            Method (_STA, 0, NotSerialized)  // _STA: Status
            {
                Return (Zero)
            }
```

これらを参照するのは `PML0` と `NFCD` だけで、どちらもすでに `_STA` が 0 です。

**導入の順序**

1. `qci2c` は `Start=4` のまま v37 で起動する。`I2C3` にはドライバの処理が入らないので、これまでどおり起動するはず [推定]。
2. 起動しなくなったときに `Start=4` へオフラインで戻せることを確認する。
3. `Start=3` にして 1 回起動し、数分間放置する（以前のクラッシュは起動の数秒後）。
4. 安定したら、`AMP0` のドライバから**読み出しだけ**を行う。reg `0x03` が両方 `0x0B73` なら成功。

ドライバパッケージを入れ直すと、`qci2c` は `Start=3` に戻ります。

## 6. 内蔵マイク（Stage 2 の準備）

内蔵マイクは TFA とも PRI_MI2S とも無関係です。すべて WCD938x の**アナログ入力**で、TX SoundWire → TX macro → `TX_CDC_DMA_TX_3` と流れます。DMIC は使いません [確認: MIX + PLT]。

| パス | 入力 | WCD938x | SoundWire | TX macro | ADC 音量 |
|---|---|---|---|---|---:|
| `handset-mic` | AMIC1 + AMIC5 | ADC1、ADC4（MUX=INP5） | `TX1_CH1`、`TX2_CH2` | DEC1←`SWR_MIC0`、DEC2←`SWR_MIC5` | 6 |
| `speaker-mic` | AMIC1 + AMIC5 | 同上 | 同上 | 同上 | 8 |
| `voice-rec-mic` | `handset-mic` と同じ | 同上 | 同上 | 同上 | 6 |
| `headset-mic`（参考） | AMIC2 | ADC2（MUX=INP2） | `TX1_CH2` | DEC0←`SWR_MIC1`、`TX_CDC_DMA_TX_4` | 12（既定） |

| 入力 | MIC BIAS（DTS） | 電圧 | 使用箇所 |
|---|---|---:|---|
| AMIC1 | BIAS1 | 2.75 V | 主マイク |
| AMIC2 | BIAS2 | 2.70 V | ヘッドセット |
| AMIC3（ADC2、INP3） | BIAS3 | 2.75 V | `dmic-endfire`、`three-mic`、`quad-mic` |
| AMIC4（ADC3、INP4） | BIAS1 | 2.75 V | `speaker-dmic-endfire`、`three-mic`、`quad-mic` |
| AMIC5（ADC4、INP5） | BIAS4 | 2.75 V | 副マイク |

- どのパスも 2 チャネルです（DEC1、DEC2）。最初の実装は AMIC1 の 1 チャネルで足ります。
- PLT では `handset-mic`、`speaker-mic`、`voice-rec-mic` の主マイクは `builtin_mic_1`（**下端**）です。主経路の AMIC1 が下端マイクと考えられます [推定]。AMIC5 の物理位置は [不明] です。
- `dmic-endfire` という名前のパスも、中身はアナログマイクです。
- コーデックのリセットは GPIO83、電源は PM7325 L17 / L18 と PM8350C BOB です。

## 7. 実装とテスト

| ファイル | 内容 |
|---|---|
| `epi_tfa9873.hxx` / `.cxx` | `ITfaBus`、`TfaAmp`（1 個）、`TfaPair`（2 個 + 共有リセット） |
| `epi_tlmm_audio.hxx` | `TlmmAudioPins<Mmio>`: GPIO97..101 の設定、保存、復元 |
| `../tests/tfa9873_test.cxx` | ホストテスト |

呼び出し順（すべて PASSIVE_LEVEL、所有者は 1 つ）:

```
起動: pins.EnableMi2s() -> pair.ColdStart(Speaker) -> ADSP で PRI_MI2S を開始 -> pair.PowerUp() -> 音声
停止: 無音 -> pair.PowerDown() -> ADSP で PRI_MI2S を停止 -> pins.SleepMi2s()
```

テストは CNT を独立に再生した結果と、実装が書いた全 256 レジスタを比べます（2 チップ × 3 プロファイル × 4 通りの初期値）。clang-cl と MSVC（どちらも `/W4 /WX`）で全項目が通り、WDK の ARM64 `/kernel` でもコンパイルできました。モックは実機の電気的な動作（クロックのロック時間、ポップ音、極性）を再現しません。

## 8. 実機で確かめること

1. reg `0x03` が両方 `0x0B73` か。
2. GPIO101 の High で両方のチップが無応答になるか（共有配線の確認）。
3. `0x20..0x27` の書いていないビット（§3.4）。
4. BCLK 開始から `CLKS`=1 までの時間。
5. 左だけ、右だけの音で、上下の対応が合っているか。
6. `0x5F[9:6]` を変えたときの音量の向きと幅（小音量で）。
