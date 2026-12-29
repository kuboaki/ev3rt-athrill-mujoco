# 実機と同じEV3RTの2値を、Athrillの上のEV3で走らせる

`workspace/sample0402`を**実機用に**ビルドしたイメージを、カーネル（TOPPERS/HRP3）ごと、変更せずに動かす。
CPU（ARM926EJ-S）とEV3の基板は[Athrill](https://github.com/toppers/athrill)が、走行体とA1コースはMuJoCoが受け持つ。
液晶はVNCで見え、走行体は窓で見える。荷物は、窓のダブルクリックで載せたり下ろしたりする。

リポジトリの直下にある手順（v850e2m用にビルドし直す方法）とは別のもの。こちらは実機と同じ`ev3_gcc`のイメージを使う。

## 1. 用意するもの

動作を確認したのはmacOS（Apple Silicon）。Linuxはx86_64のUbuntu 24.04でビルドとインストールまで確認し、走らせるのは未確認。
x86_64ではAVXのあるCPUを使う（MuJoCoが使う。AVXのないエミュレーターでは落ちる）。

| もの | 入手先 |
| --- | --- |
| Git、Ruby、Python 3.12、CMake 3.24以上、C++20のコンパイラ、GLFW 3、Boostのヘッダー | macOSは Xcode Command Line Tools と `brew install cmake glfw boost`。Ubuntuは `apt install git ruby python3-dev python3-venv build-essential cmake libegl-dev libgl-dev libglfw3-dev libboost-dev` |
| Arm用のGCC（`arm-none-eabi-gcc`） | EV3RTのビルドに使う。10.2.1で確認 |
| VNCのビューア | EV3の液晶とボタン |

次の2つは、このリポジトリに入っていない。それぞれの使用条件を読んで、自分で用意する。

- **EV3RTのイメージ**: 2章で作る。
- **カラーセンサー用のライブラリ**: [hakoniwa-sensor-proのv1.2.0](https://github.com/hakoniwalab/hakoniwa-sensor-pro/releases/tag/v1.2.0)
  から自分のOSのzipを取り、展開する。使うのは`lib/hakoniwa_sensor_pro.so`。

作業フォルダを1つ作り、2つのリポジトリを並べる。パスにコンマを含めない。

```bash
mkdir ev3-demo && cd ev3-demo
git clone https://github.com/hakoniwalab/hakoniwa-business-pack.git
git clone https://github.com/kuboaki/ev3rt-athrill-mujoco.git
```

確認した`hakoniwa-business-pack`の版は`f7d18e0`（2026-12-29）。新しい版で動かない時は、この版にする。

```bash
git -C hakoniwa-business-pack checkout f7d18e0
```

## 2. EV3RTのイメージを作る

同じ作業フォルダで行う。

```bash
git clone https://github.com/ev3rt-git/ev3rt-hrp3.git
cd ev3rt-hrp3
git checkout 611e983
git submodule update --init modules/btstack modules/mbed-on-toppers modules/usblib sdk
cp -R ../ev3rt-athrill-mujoco/workspace/sample0402 sdk/workspace/
cd sdk/workspace
make img=sample0402
cd ../../..
```

`sdk/OBJ/hrp`ができれば成功。最後に`mkimage: command not found`と出ても、使うのは`hrp`なので問題ない。

## 3. ビルドする

`hakoniwa-business-pack`で実行する。必要な部品は、決まった版がGitHubから作業フォルダに入る。

```bash
cd hakoniwa-business-pack
export HAKONIWA_SENSOR_LIBRARY=<展開したフォルダ>/lib/hakoniwa_sensor_pro.so
export EV3RT_IMAGE=$PWD/../ev3rt-hrp3/sdk/OBJ/hrp
python3 tools/workspace.py enter
```

プロンプトに`(hako)`が付く。続けて、その中で実行する。4章と5章も同じ中で行う。終わる時は`exit`。

```bash
R=../ev3rt-athrill-mujoco/athrill/recipes/ev3rt-athrill-mujoco.yaml
python3 tools/recipe.py plan --recipe $R
python3 tools/recipe.py configure --recipe $R
python3 tools/recipe.py build --recipe $R
python3 tools/recipe.py install --recipe $R
```

ターミナルを開き直したら、2つの`export`、`enter`、`R=`をもう一度行う。

## 4. 走らせる

```bash
python3 tools/recipe.py launch --recipe $R
```

1. 走行体の窓が開く。EV3は電源が切れた状態で待つ。
2. VNCのビューアを`127.0.0.1:5930`につなぐ。つながるとEV3が起動する。
3. 起動から4〜15秒の間に、ビューアでEnter（中央ボタン）を押す。プログラムが始まる。
4. 液晶が荷物待ちになったら、窓で荷台をダブルクリックする。荷物が荷台に落ち、走り出す。
5. 配達先の壁で止まったら、荷物をダブルクリックする。荷物が消え、車庫へ向かう。

荷物が床に落ちた時は、荷物をダブルクリックして消し、荷台をダブルクリックしてやり直す。

走っている間に荷物を下ろすと、走行体は止まり、警告音を鳴らして待つ（音は5秒ごと）。載せ直すと、続きを走る。
荷物を待つ間は10秒ごとに、配達先で下ろすのを待つ間も10秒ごとに、別の音が鳴る。どれも`sample0402`の動き。

EV3の時間で150秒たつと、自動で終わる。途中で終わる時は、Ctrl+Cを押すか、窓を閉じる。

| 変数 | 意味 |
| --- | --- |
| `EV3_WINDOW=0` | 窓を開かない |
| `EV3_SOUND=1` | ブザーを鳴らす（省略時は、ファイルに記録だけする） |
| `EV3_VNC_PORT` | 液晶のポート（省略時は5930） |
| `EV3_REPLAY=<csv>` | 記録したクリックを再生する。ビューアをつながなくても走る |
| `EV3RT_SDCARD=<イメージ>` | SDカード（省略時は空のカード） |
| `EV3_COURSE=<manifest.json>` | 別のコース |

クリックは毎回`work/recipes/ev3rt-athrill-mujoco/runs/run-*/clicks.csv`に残る。`clicks/example.csv`は記録の例。

## 5. 同じ結果になるかを確かめる

窓も液晶も開かず、できるだけ速く70秒分を走らせる。

```bash
. work/recipes/ev3rt-athrill-mujoco/activate
E="$HAKO_RECIPE_REPOSITORY/athrill"
"$HAKO_FOUNDATION_PYTHON" "$E/tools/ev3.py" check
"$HAKO_FOUNDATION_PYTHON" "$E/tools/ev3.py" check --replay "$E/clicks/example.csv"
```

参照値は次のとおり。210億クロック（300 MHzで70秒）、A1コース（`../mujoco/course/a1.png`）、空のSDカード、
レシピに書いた部品の版、2章で作ったイメージで走らせた、`trace.csv`のSHA-1。1 msごとに1行ある。
macOS（Apple Silicon）で確かめた値で、Linuxで同じ値になるかは未確認。

| 走らせ方 | SHA-1 |
| --- | --- |
| 荷物の代わりに、決まった時刻に指で荷台を押す | `e3464477f2fd0863ea9a8551bf10b3ec36007f3d` |
| `clicks/example.csv`の再生 | `e4ba600d7b29079029c0853112c4f321ba7c71d7` |

モデル、コースの絵、SDカードの中身、部品の版、CPUの種類を変えると値は変わる。その時は、同じ条件の2回が一致するか（`--runs 2`）と、
表示される停止位置や接触の時刻で比べる。

## 6. 中身

| フォルダ | 中身 |
| --- | --- |
| `body/` | 走行体の物理モデル（`transporter/robot.xml`）と、モーター・センサーのJSON |
| `course/a1/` | A1コース。床の絵は`../mujoco/course/a1.png` |
| `click/` | 荷物とクリックのクラス、走行体の窓、部品を組み合わせる`create.cpp` |
| `window/` | 窓の見た目。`../mujoco/`のメッシュを使う |
| `recipes/`、`tools/` | レシピと、ビルド・起動の道具 |

物理の計算には`body/`の箱のモデルを、見た目には`../mujoco/`のメッシュを使う。
質量や位置を変える時は`body/transporter/robot.xml`を直し、もう一度`install`を行う。

`athrill/`の中のファイルはMITライセンス（[LICENSE](LICENSE)）。EV3RTと、カラーセンサー用のライブラリには、それぞれのライセンスがある。
