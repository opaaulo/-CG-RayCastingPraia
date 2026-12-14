cmake_minimum_required(VERSION 3.10)
project(raycasting_cg CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)   # gnu++11 (o MinGW esconde partes da API do Windows em modo estrito)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Sempre com otimizacao, mesmo em build Debug (o VS Code / CMake Tools costuma compilar em Debug,
# que usa -O0 e deixa o ray caster umas 5 vezes mais lento: janela demora a abrir e a camera trava)
if(NOT MSVC)
  add_compile_options(-O2)
endif()

# Partes 1 a 4 e 6: programas de console que geram arquivos .bmp
set(CONSOLE_PROGRAMS esferas iluminacao objetos transformacoes projecoes)
foreach(prog ${CONSOLE_PROGRAMS})
  add_executable(${prog} src/${prog}.cpp)
endforeach()

# OpenMP e opcional (so deixa o render mais rapido nos programas de console)
find_package(OpenMP QUIET)
if(OpenMP_CXX_FOUND)
  foreach(prog iluminacao objetos transformacoes projecoes)
    target_link_libraries(${prog} PRIVATE OpenMP::OpenMP_CXX)
  endforeach()
endif()

set(ALL_PROGRAMS ${CONSOLE_PROGRAMS})

# Parte 5: farol (programa completo com janela do Windows; so compila no Windows)
if(WIN32)
  add_definitions(-D_WIN32_WINNT=0x0601 -D_WIN32_IE=0x0600)
  add_executable(farol WIN32 src/farol.cpp)
  target_link_libraries(farol PRIVATE gdi32 comctl32 comdlg32)
  list(APPEND ALL_PROGRAMS farol)
else()
  message(STATUS "farol (janela do Windows) ignorado: so compila no Windows.")
endif()

# Caminho da pasta assets/ do codigo-fonte, gravado dentro dos programas:
# assim eles acham as texturas e os .obj de qualquer pasta em que forem rodados.
foreach(prog ${ALL_PROGRAMS})
  target_compile_definitions(${prog} PRIVATE ASSETS_DIR="${CMAKE_SOURCE_DIR}/assets")
endforeach()

# (Opcional) Copia tambem as texturas e os modelos para a pasta de cada executavel
foreach(prog ${ALL_PROGRAMS})
  add_custom_command(TARGET ${prog} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${CMAKE_SOURCE_DIR}/assets/areia.bmp
            ${CMAKE_SOURCE_DIR}/assets/listras.bmp
            ${CMAKE_SOURCE_DIR}/assets/estrela.obj
            ${CMAKE_SOURCE_DIR}/assets/WoodenBoat.obj
            ${CMAKE_SOURCE_DIR}/assets/beach_ball.obj
            ${CMAKE_SOURCE_DIR}/assets/beach_ball.bmp
            ${CMAKE_SOURCE_DIR}/assets/Rock_1.OBJ
            ${CMAKE_SOURCE_DIR}/assets/Rock_1.bmp
            $<TARGET_FILE_DIR:${prog}>)
endforeach()
