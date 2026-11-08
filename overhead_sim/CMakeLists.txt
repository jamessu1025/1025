cmake_minimum_required(VERSION 3.8)
project(overhead_sim)

find_package(ament_cmake REQUIRED)

# 沒有要編譯的程式，只把檔案裝到 install/overhead_sim/share/overhead_sim/ 底下
# 這樣 ros2 launch overhead_sim ... 和 $(find overhead_sim) 才找得到
install(DIRECTORY launch worlds urdf models DESTINATION share/${PROJECT_NAME})

ament_package()
