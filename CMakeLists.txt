# Host-side contract tests. Build firmware from each ESP-IDF project directory.
cmake_minimum_required(VERSION 3.16)
project(esp_zigbee_matter_ecosystem VERSION 2.0.0 LANGUAGES C)
enable_testing()
add_subdirectory(tests)
