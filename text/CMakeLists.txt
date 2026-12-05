cmake_minimum_required(VERSION 3.10)
project(school_competition_code)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)

# ---- zbar（只有 qr_scan 需要，但强烈建议）----
# 本机 OpenCV 未链接 QUIRC，QRCodeDetector 只能检测、不能解码；
# 必须启用 zbar 才能真正解出二维码内容。
find_library(ZBAR_LIB NAMES zbar)
if(ZBAR_LIB)
    message(STATUS "zbar: ${ZBAR_LIB} -> qr_scan 已启用 zbar 解码 (HAVE_ZBAR)")
else()
    message(WARNING "未找到 libzbar！qr_scan 将解不出任何二维码。"
                    "请执行: sudo apt install libzbar-dev")
endif()

# 两个程序共用的编译设置。第三个参数 ON 的程序才定义 HAVE_ZBAR 并链接 zbar
function(add_vision_target name src USE_ZBAR)
    add_executable(${name} ${src})
    target_include_directories(${name} PRIVATE ${OpenCV_INCLUDE_DIRS} ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(${name} ${OpenCV_LIBS})
    if(USE_ZBAR AND ZBAR_LIB)
        target_compile_definitions(${name} PRIVATE HAVE_ZBAR)
        target_link_libraries(${name} ${ZBAR_LIB})
    endif()
endfunction()

# 图案识别：判断 left / right，不依赖 zbar
add_vision_target(shape_detect shape_detect.cpp OFF)

# 二维码扫描 + A* 最短路径
add_vision_target(qr_scan qr_scan.cpp ON)