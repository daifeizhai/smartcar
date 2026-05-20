# 主程序
add_executable(new_smartcar_demo main.cpp)

# 链接 OpenCV 库
target_link_libraries(new_smartcar_demo
    PRIVATE
        Threads::Threads
        common_lib
        ${OpenCV_LIBS}
)