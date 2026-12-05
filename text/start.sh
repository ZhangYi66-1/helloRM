#!/usr/bin/env bash
# ============================================================================
#  ./start.sh  —— 一键编译，并运行其中一个程序（两个程序都只接摄像头，不用串口）
# ----------------------------------------------------------------------------
#  用法：
#      ./start.sh shape              编译 + 运行图案识别（判断 left / right）
#      ./start.sh qr                 编译 + 运行二维码扫描 + A* 最短路径
#      ./start.sh qr 某张图.png       不开摄像头，只在这张图片上解码（离线测试）
#      ./start.sh shape 某张图.png    不开摄像头，只在这张图片上识别（离线测试）
#  不带参数只编译，不运行。
#  首次使用前（如果提示 Permission denied）：
#      chmod +x start.sh
#  结果图都存在工程根目录的 result/ 里（终端最后会列出绝对路径）。
# ============================================================================
set -e

# 切到脚本所在目录，保证 result/ 生成在工程根目录（不是 build/ 里）
cd "$(dirname "$0")"

echo "==> [1/2] 配置 + 编译"
cmake -S . -B build
cmake --build build -j 2

PROG="$1"
shift || true
case "$PROG" in
    shape) echo "==> [2/2] 运行图案识别 shape_detect"; exec ./build/shape_detect "$@" ;;
    qr)    echo "==> [2/2] 运行二维码扫描 qr_scan";      exec ./build/qr_scan "$@" ;;
    *)     echo "==> 编译完成（没有指定要运行的程序）" ;;
esac
