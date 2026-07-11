# 距離70以上のデータのみを使用し、センサ値($2)から距離($1)を求める
# 1. 二次関数の定義
f(x) = a * x**2 + b * x + c

# 2. パラメータの初期値
a = 0.001
b = -1.0
c = 500

# 3. センサ値(2列目)をX、距離(1列目)をYとしてフィッティング
# 距離が70以上（1列目が70以上）のデータだけを計算対象にする
fit f(x) '2431026_data.txt' using 2:1 every ::7 via a, b, c

# 4. グラフの描画（確認用）
plot '2431026_data.txt' using 2:1 every ::7 with points title "Raw Data (Dist >= 70)", \
     f(x) with lines title "Fitted Polynomial"