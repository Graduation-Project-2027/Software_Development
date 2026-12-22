cmake_minimum_required(VERSION 3.20.0)

# Zephyr splits these lists on spaces, and the project path has spaces ("Ah Shit Here We Go Again"):
# give the files relative to this folder so the absolute path never goes through that split.
set(DTC_OVERLAY_FILE app.overlay)
set(CONF_FILE prj.conf)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(blackpill_zephyr)

# PlatformIO compiles the sources itself (platformio.ini, build_src_filter); this list only tells
# CMake the languages and gives the usual west workflow something to build.
target_sources(app PRIVATE ../src/main.cpp)
