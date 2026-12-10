# Femto CANトリガー撮影

[English](./README.md)

Orbbecカメラの最新フレームを、CANで受信したGNSS時刻に対応付けて保存します。このREADMEは `CanTriggerCapture` を使用するCANモードについて説明します。

## 動作環境と準備

- Windows、Visual Studio 2022（C++、v143ツールセット）
- Orbbecカメラ、Orbbec SDK、OpenCV
- LAWICEL CAN-USBアダプタ。Debug x64構成ではCANUSB DLLとimport libraryも各自ダウンロードが必要
- `SerialReadDll` のライブラリと実行時DLL
- GNSS時刻を含むCANメッセージを送信する機器

[`fento_2.sln`](./fento_2.sln) をVisual Studioで開き、環境に合わせてインクルードパスとライブラリパスを設定してビルドしてください。現在の [`fento_2.vcxproj`](./fento_2.vcxproj) には開発環境固有の絶対パスが含まれています。`Debug | x64` と `Release | x64` の設定も異なり、後者にはCANライブラリのリンク設定がないため、使用する構成に応じて修正が必要です。実行時にはOrbbec SDK、CAN-USB、SerialReadDllなどの必要なDLLを読み込めるようにしてください。

リポジトリには `x64\Debug` のDebug実行ファイル、設定ファイル、Orbbec・SerialReadDllのDLLとOrbbecの拡張DLLを含みます。LAWICELのDLLとimport libraryは含まれないため、下記の手順で各自入手してください。`x64\Debug` をカレントディレクトリとして実行してください。このDebugビルドには別途、Visual Studio 2022のx64 Debugランタイム（`MSVCP140D.dll`、`VCRUNTIME140D.dll`、`VCRUNTIME140_1D.dll`、`ucrtbased.dll`）とFTDI D2XXドライバの `FTD2XX.dll` が必要です。Debugランタイムは再配布対象ではないため含めていません。別の出力ディレクトリで実行する場合も必要なDLLを別途配置してください。

### LAWICEL CANUSB DLLとライブラリの入手

[LAWICEL CANUSBサポートページ](https://www.canusb.com/support/canusb-support/)から公式の「CANUSB DLL Driver Package」を各自ダウンロードし、64-bit版のファイルを次の場所に配置してください。

- ZIP内の `dll64/canusbdrv64.dll` → `x64\Debug\canusbdrv64.dll`
- ZIP内の `lib64/canusbdrv64.lib` → `lib\canusbdrv64.lib`

`Debug | x64` 構成は `lib\canusbdrv64.lib` をリンクし、実行時に `x64\Debug\canusbdrv64.dll` を読み込みます。これらのファイルはリポジトリには含まれず、Gitの追跡対象からも除外されています。再配布条件の確認状況は [`LAWICEL-CANUSB-NOTICE.md`](./LAWICEL-CANUSB-NOTICE.md) を参照してください。

Orbbec SDK 2.4.11のライセンスは [`OrbbecSDK-LICENSE.txt`](./x64/Debug/OrbbecSDK-LICENSE.txt)、ソースコードは [OrbbecSDK_v2](https://github.com/orbbec/OrbbecSDK_v2/tree/v2.4.11) を参照してください。

## config.txtの編集

起動時に**カレントディレクトリ**の `config.txt` を読み込みます。実行ファイルのある場所とは限らないので、起動時のカレントディレクトリに設定ファイルを置いてください。

[`config.txt`](./config.txt) の例:

```text
GNSS Connect : false
GNSS COM : 4
IMU Connect : false
IMU COM : 6
Device count : 2
CAN mode : true
```

各行は `項目 サブ項目 : 値` の形式で、コロンの前後を空白で区切ります。`true` は小文字で指定してください。

| 項目 | 説明 |
| --- | --- |
| `Device count` | 使用するカメラ台数。接続台数以下の整数を指定します。 |
| `CAN mode` | `true` でCANモードを使用します。`false` では通常撮影モードになります。 |
| `GNSS Connect`、`GNSS COM` | 通常撮影モードのGNSSシリアル接続設定。CANモードでは使用しません。 |
| `IMU Connect`、`IMU COM` | 通常撮影モードのIMUシリアル接続設定。CANモードでは使用しません。 |

CANモードでは、GNSS時刻をシリアルポートではなくCANメッセージから取得します。設定を省略した場合のカメラ台数は3、CANモードは `false` です。設定ファイル自体がない場合は起動できません。

## 起動とCAN入力

1. カメラとCAN-USBアダプタを接続し、CAN送信機器を接続します。
2. `config.txt` の `Device count` と `CAN mode : true` を設定します。
3. `config.txt` を置いたディレクトリをカレントディレクトリとして実行ファイルを起動します。

CANのビットレートは **500 kbit/s**、対象IDは **0xC1** です。データの0〜3バイトをリトルエンディアンの符号なし整数として読み、100で割った値をGNSS時刻として使用します。`data[5]`（6バイト目）が `0x00` の場合は終了指示として扱います。

受信バッファに複数のメッセージがある場合は、読み切った中の最新の `0xC1` のみをトリガーとして採用します。各カメラはその時点の最新フレームを保存キューに渡します。カメラの画像はカラーが3840×2160、MJPG、15 fps、深度が512×512、Y16、15 fpsです。

**GNSS時刻ごとに1枚という制限はありません。** 同じ時刻の `0xC1` を別々に受信すると、同じカメラで複数回保存されることがあります。また、カメラのフレームが更新される前に複数のトリガーが来ると、同じフレームを再利用する場合があります。トリガーの取りこぼしやフレーム未取得により、すべてのトリガーで保存されるとは限りません。

## 保存先とファイル

画像は**実行ファイルのあるディレクトリ**に保存されます。各カメラの撮影スレッド開始時に作られる日時フォルダーの下に、シリアル番号ごとのフォルダーが作成されます。

```text
実行ファイルのディレクトリ/
  YYYYMMDD_HHMMSS/
    カメラのシリアル番号/
      HHMMSSmmm_GNSS時刻_color.jpg
      HHMMSSmmm_GNSS時刻_depth.y16
      trigger_log.csv
      missed_frame.csv
```

- ファイル名先頭の時刻は画像の**保存処理時**のPCローカル時刻です。撮影時刻やCAN受信時刻ではありません。
- カラーはJPEG、深度は生のY16データです。`missed_frame.csv` はカラーまたは深度のフレームがない場合に記録されます。
- カメラごとの日時フォルダーは各スレッドで決定されるため、開始時刻が秒をまたぐと別フォルダーになる場合があります。
- カメラパラメータのCSVは、実行ファイルのディレクトリではなく、起動時のカレントディレクトリに出力されます。

### trigger_log.csv

保存処理ごとに次の情報を記録します。

| 列 | 内容 |
| --- | --- |
| `save_pc` | 保存処理時のPCローカル時刻（`HHMMSSmmm`） |
| `gnsstime` | CANから取得したGNSS時刻 |
| `recv_tod_s` | CAN受信処理時のPCローカル時刻（その日の開始からの秒） |
| `color_tod_s`、`depth_tod_s` | SDKのフレーム受信時刻をローカルの秒に変換した値。フレームがない場合は0 |
| `color_sys_ms` | カラーフレームのSDKシステム時刻（Unix epochからのミリ秒）。フレームがない場合は0 |
| `can_ts_ms` | CANアダプタが付与したタイムスタンプ（ミリ秒、周回あり） |
| `trigger` | この保存処理に対応する受信トリガー番号 |
| `drained` | この受信処理でFIFOから読み出したCANメッセージの総数（`0xC1` 以外も含む） |
| `save_queue` | このタスクを投入する直前の保存キュー長 |

異なるPCの `recv_tod_s` を直接比較する場合は、PC間の時計差に注意してください。

## 現状の終了動作について

終了指示を受けるとCAN受信ループは終了しますが、現在の実装は保存スレッドの終了条件を満たさないため、プログラム全体が自動終了しない場合があります。強制終了すると保存キュー内の画像が失われる可能性があるため、終了処理は今後の修正が必要です。
