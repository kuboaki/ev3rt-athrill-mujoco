# EV3RT × Athrill × MuJoCo 移植プロジェクト

EV3RT(TOPPERS/HRP3)実機アプリ（ライントレース＋荷台/バンパーのタッチ判定＋側壁監視の超音波判定）を、
**cfgファイルとアプリソースを実機と共通のまま**、MuJoCo上でシミュレーションできるようにするための作業記録。

実機とシミュレータは独立動作でよい（協調動作は不要）。Mac（Apple Silicon）・Windowsの両方で動かしたいという要件から、
最終的に「Athrill（命令セットシミュレータ）上で実機用バイナリをそのまま実行する」方式を採用した。

このリポジトリには**自作部分のみ**を収録している。TOPPERS/ETロボコンの各リポジトリ本体は含めず、
下記の手順で clone し、同梱の patch を当ててから使う。

## 現在地（2026-07-24時点）

- ✅ 実機アプリ（`sample04-02`。ライントレース＋バンパー＋荷台＋超音波の状態機械）が、**ソースコードを一切改変せずに**
  Athrill（v850e2m ターゲット）上でビルド・実行できることを実証済み。
- ✅ Athrill の VDEV（仮想デバイス）機構を使い、外部プロセスからセンサー値を注入し、モーター出力を読み取れることを実証済み。
- ⬜ VDEV とHakoniwa PDU（MuJoCo側）を橋渡しする常駐プロセスは未実装（次の作業）。
- ✅ ロボットのMuJoCoモデルとA1走行コースを作成し、静止・直進・旋回・バンパーの動作を確認済み（[手順書](mujoco/GUIDE.md)）。

## アーキテクチャ決定の経緯（詰まった点と教訓）

1. **最初はASPカーネルのホストネイティブ移植を検討したが断念**。`toppers-asp3-for-linux` の `macosx_xcode`/`linux_gcc`
   ターゲットは、タスク切替を `jmp_buf` 内のPC/SPオフセット直接書き換えで実装しており、値がCPUアーキ依存の決め打ちだった。
   32bit Intel(i386)専用で、x86_64は書きかけの`#error`のまま放置、arm64は完全未対応。Windows/WSL2でも同種の壁にぶつかる見込みとなり、
   Mac・Windows両対応という要件のため断念。
2. **Athrill（命令セットシミュレータ）方式に転換**。EV3実機CPU(ARM926EJ-S/AM1808)を命令セットレベルでエミュレートするため、
   ホストCPUアーキテクチャに依存しない。
3. **最初 `toppers/ev3rt-athrill-ARMv7-A`（2020年版）を試したが、周期ハンドラAPI(`EV3_CRE_CYC`)が未実装のまま放置されていた**
   （`_initialize_ev3api_cyc()` の呼び出しが `#if 0 //TODO` でコメントアウトされていた）。さらに調査の結果、
   `ev3_sta_cyc`/`ev3_stp_cyc`/`EV3_CRE_CYC` はEV3RT自体でβ7-3/v1.0以降**廃止されたAPI**であり、
   本来はカーネル標準の `sta_cyc`/`stp_cyc`/`CRE_CYC`（HRP3の通知機構 `TNFY_ACTTSK` 込み）を直接使うべきと判明
   （参考: https://toppers.jp/trac_user/ev3pf/wiki/FAQ ）。`ev3rt-athrill-ARMv7-A` のカーネルはこの通知機構を持たない
   古いASPだったため、この方針転換は行き止まりだった。
4. **ETロボコン公式環境 `ETrobocon/etrobo` が実際に使っている `toppers/ev3rt-athrill-v850e2m` +
   `toppers/athrill-target-v850e2m` に切り替えたところ解決**。CPUアーキこそ実機と異なる(V850e2m)が、
   カーネルは `TNFY_ACTTSK` を実装したASP3で、`DOMAIN`/`ATT_MOD`（HRP3方言のcfg構文）にも対応しており、
   実機のapp.cfgをそのまま受け付ける。

## セットアップ手順

### 1. 依存リポジトリの取得とパッチ適用

```bash
mkdir -p ~/Projects/ev3rt_mujoco
cd ~/Projects/ev3rt_mujoco

git clone --recursive https://github.com/toppers/athrill-target-v850e2m.git
git clone https://github.com/toppers/ev3rt-athrill-v850e2m.git

# Ruby3対応・configure.rbのバグ修正パッチを適用
cd ev3rt-athrill-v850e2m
git apply /path/to/ev3rt_mujoco_porting/patches/ev3rt-athrill-v850e2m/0001-ruby3-and-configure-fixes.patch
rbenv local 3.4.4   # Ruby 2.7系にはshell gemがなくエラーになるため。gem install shell が必要な場合あり
```

`athrill-target-v850e2m` 側は今回パッチ不要だった（ARMv7-A版で必要だった `cpuemu.c` の `bool`/`std_bool` 型不一致修正は、
このリポジトリが参照する athrill サブモジュールのコミットには存在しなかった）。

### 2. v850-elf クロスツールチェーンの取得（Apple Silicon ネイティブ）

ETロボコン公式配布のプリビルドパッケージを使う。

```bash
mkdir -p ~/Projects/ev3rt_mujoco/toolchains
cd ~/Projects/ev3rt_mujoco/toolchains
curl -L -o athrill-gcc-package-mac_arm64.tar.gz \
  https://etrobocon.github.io/etroboEV3/athrill-gcc-package-mac_arm64.tar.gz
tar xzf athrill-gcc-package-mac_arm64.tar.gz
export PATH="$HOME/Projects/ev3rt_mujoco/toolchains/athrill-gcc-package/usr/local/athrill-gcc/bin:$PATH"
```

Intel Mac の場合は `athrill-gcc-package-mac_x86_64.tar.gz` を使う。

### 3. Athrill 本体（v850e2m ターゲット）のビルド

**`cmake` ではなく `build_mac/Makefile` を使うこと。** `CMakeLists.txt` は `-D DISABLE_DEVICE_VDEV` を
無条件に定義してしまうバグがあり、VDEV機構が一切初期化されないままCPUがVDEVアドレスにアクセスして例外停止する。

```bash
cd ~/Projects/ev3rt_mujoco/athrill-target-v850e2m/build_mac
make etrobo_optimize=true
# => ./athrill2 が生成される
```

### 4. アプリのビルド

実機アプリ（例: `sample04-02`、より単純な `sample03`）と、依存する共通モジュール（`util.c`/`timer.c`/`horn.c` など）を
`ev3rt-athrill-v850e2m/sdk/workspace/<app名>/` にコピーし、`Makefile.inc` を作成する
（本リポジトリの `workspace/sample0402/Makefile.inc` を参照。APPL_COBJSに依存モジュールを追加するだけでよい）。
`memory_mmap.txt`/`device_config_mmap.txt`/`memory.txt`/`device_config.txt` は
`sdk/workspace/base_practice_1/` 等の既存サンプルからコピーして流用できる。加えて8KBのゼロ埋めmmapファイルを作成:

```bash
cd ~/Projects/ev3rt_mujoco/ev3rt-athrill-v850e2m/sdk/workspace/sample0402
dd if=/dev/zero of=athrill_mmap.bin bs=1k count=8
dd if=/dev/zero of=unity_mmap.bin bs=1k count=8
```

ビルドは **`app=` ではなく `img=` を使うこと。** `app=` は実機SDカード用の動的ロードモジュール向けで
`target/ev3_gcc`（実機ターゲット）に固定されている。`img=` が静的イメージ（Athrillシミュレータ向け）で、
`-T` オプションで指定したターゲット（v850_gcc）を正しく使う。

```bash
export PATH="$HOME/Projects/ev3rt_mujoco/toolchains/athrill-gcc-package/usr/local/athrill-gcc/bin:$PATH"
cd ~/Projects/ev3rt_mujoco/ev3rt-athrill-v850e2m/sdk/workspace
make img=sample0402
cp ../OBJ/asp sample0402/
```

### 5. Athrill 上での実行

```bash
cd ~/Projects/ev3rt_mujoco/ev3rt-athrill-v850e2m/sdk/workspace/sample0402
~/Projects/ev3rt_mujoco/athrill-target-v850e2m/build_mac/athrill2 \
  -c1 -t 20000000 -m memory_mmap.txt -d device_config_mmap.txt asp
```

正常起動すると以下のバナーが表示される（EV3RT+Athrillの組み合わせはHakoniwaコミュニティ側で
もともと想定されている構成であることが、このバナー文言からも分かる）:

```
Powered by TOPPERS/ASP3 RTOS of Hakoniwa
Initialization is completed..
```

## VDEV（センサー/モーターの橋渡し）の検証

Athrill には CPU アドレス空間の固定領域を、ホスト側のmmapファイル経由で外部プロセスに橋渡しする
VDEV機構が標準搭載されている。詳細なレジスタマップは [`docs/vdev_protocol.md`](docs/vdev_protocol.md) を参照。

`scripts/vdev_poke.py` で、センサー値の注入とモーター出力の読み取りを検証した:

```bash
# センサー値を書き込む（RXファイル = unity_mmap.bin）
python3 scripts/vdev_poke.py write_rx unity_mmap.bin

# athrill2 を実行...

# モーター出力を読む（TXファイル = athrill_mmap.bin）
python3 scripts/vdev_poke.py read_tx athrill_mmap.bin
```

反射光センサーを「ライン上」、荷台タッチセンサーを「押されている」状態にして実行したところ、
`POWER_A(left)=0 POWER_C(right)=20` という、実機アプリの `driver_turn_left()` が期待する出力と完全一致する
結果が得られ、周期ハンドラ→状態機械→センサー判定→モーター出力という一連の流れが無改造のまま動作することを確認した。

## 疎通確認用の最小構成アプリ (`sample03`)

`sample04-02` より単純な `sample03`（モーター2つ＋カラーセンサー1つ＋タッチセンサー1つ、`util.c`のみ依存）を、
Athrill⇔Hakoniwa PDU 橋渡しプロセスの疎通確認用に選定した。`workspace/sample03/` に一式を収録している。
同様の手順（`img=sample03` でビルド）で動作確認済み。走行体はLEGO実機モデルをそのまま使わず、
疎通確認用の形式的な単純ロボットをMuJoCoで別途用意する方針。橋渡しプロセスの実装言語はC/C++とし、
`hakoniwa-core-pro` のC++ API（`HakoniwaAssetLifecycle`経由）を直接使う
（EV3RTアプリ自体がC/C++であり、橋渡しをPythonにすると開発・実行環境にvenv/uv等のPython整合を
別途要求することになるため）。

## 次の作業

1. VDEV の mmap ファイルを継続的に読み書きする常駐ブリッジプロセスを実装する。
2. ブリッジプロセスを Hakoniwa PDU（`hakoniwa-core-pro`）に接続し、MuJoCo 側のロボットアセットと結合する
   （PDUのパターンは別プロジェクト `hakoniwa-mujoco-robots` の `libspikehat_pdu` を踏襲する）。
3. 走行体の質量と重心を実測し、[MuJoCoモデル](mujoco/README.md)に反映する（[手順書](mujoco/GUIDE.md)の8章）。
4. Athrillのクロックをシム時間（MuJoCoステップ）に同期させる方式を検討する。VDEVのTX/RXヘッダに
   `micon_simtime`/`unity_simtime` という時刻交換フィールドが既にあるため、これを使えば実現できる見込み。

## 参考リンク

- EV3RTコンフィギュレータのRuby3対応: https://qiita.com/kuboaki/items/00ed6c993849d1061c1e
- EV3RT周期ハンドラAPIの変更点（FAQ）: https://toppers.jp/trac_user/ev3pf/wiki/FAQ
- ETロボコン公式環境: https://github.com/ETrobocon/etrobo
- Athrill本体: https://github.com/toppers/athrill
- toppers/ev3rt-athrill-v850e2m: https://github.com/toppers/ev3rt-athrill-v850e2m
- toppers/athrill-target-v850e2m: https://github.com/toppers/athrill-target-v850e2m
