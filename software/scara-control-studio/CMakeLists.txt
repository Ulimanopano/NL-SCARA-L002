cmake_minimum_required(VERSION 3.16)
project(SCARAControlApp VERSION 0.9.0)
set(SCARA_VERSION_LABEL "${PROJECT_VERSION}-beta")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Set Qt path for MSVC
set(CMAKE_PREFIX_PATH "C:/Qt/6.10.1/msvc2022_64")

# Find packages
find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets SerialPort Network OpenGL OpenGLWidgets Test)

# Enable Qt MOC
set(CMAKE_AUTOMOC ON)

# Todo el código de la app menos main(): lo comparten el ejecutable y las pruebas de la GUI
set(SOURCES

    # Control system (new architecture)
    src/control/safety/gcode_validator.cpp
    
    # Simulation trajectory system
    src/simulation/trajectory/simulation_trajectory.cpp

    # Ficha del robot, cinemática con límites y planificador de trayectorias
    src/motion/robot_spec.h
    src/motion/scara_kinematics.cpp
    src/motion/scara_kinematics.h
    src/motion/path_planner.cpp
    src/motion/path_planner.h

    src/simulation/kinematics/forward_kinematics.cpp
    src/simulation/kinematics/inverse_kinematics.cpp
    src/simulation/kinematics/robot_model.cpp
    src/simulation/animation/trajectory_animator.cpp
    src/simulation/visualization/visualizer_3d.cpp
    src/simulation/visualization/pose_smoother.cpp
    src/simulation/visualization/pose_smoother.h
    src/simulation/visualization/scara_model.cpp
    src/simulation/visualization/scara_model.h
    src/simulation/visualization/scara_parts.cpp
    src/simulation/visualization/scara_parts.h
    src/simulation/visualization/scara_explode.cpp
    src/simulation/visualization/scara_explode.h
    src/simulation/simulation_controller.cpp

    # Simulation headers
    src/simulation/simulation_controller.h
    src/simulation/kinematics/forward_kinematics.h
    src/simulation/kinematics/inverse_kinematics.h
    src/simulation/kinematics/robot_model.h
    src/simulation/animation/trajectory_animator.h
    src/simulation/visualization/visualizer_3d.h
        
        # Core systems
    src/profiles/profile_manager.cpp

    # CAM system
    src/cam/core/image_data.h
    src/cam/core/contour.h
    src/cam/core/toolpath.h
    src/cam/core/toolpath_types.h
    src/cam/loaders/design_loader.cpp
    src/cam/loaders/design_loader.h
    src/cam/processors/image_processor.cpp
    src/cam/processors/image_processor.h
    src/cam/generators/path_generator.cpp
    src/cam/generators/path_generator.h
    src/cam/generators/raster_generator.cpp
    src/cam/generators/raster_generator.h
    src/cam/exporters/gcode_exporter.cpp
    src/cam/exporters/gcode_exporter.h
    src/cam/preview/cam_preview_widget.cpp
    src/cam/preview/cam_preview_widget.h

    # Communication system
    src/communication/comm_types.h
    src/communication/comm_events.h
    src/communication/deterministic_comm.h
    src/communication/deterministic_comm.cpp
    src/communication/fluid/fluid_protocol.h
    src/communication/fluid/fluid_protocol.cpp
    src/communication/fluid/fluid_parser.h
    src/communication/fluid/fluid_parser.cpp
    src/communication/transport/i_transport.h
    src/communication/transport/serial_transport.h
    src/communication/transport/serial_transport.cpp
    src/communication/transport/tcp_transport.h
    src/communication/transport/tcp_transport.cpp
    # FluidNC simulado (no abre puertos)
    src/communication/virtual/sim_clock.h
    src/communication/virtual/sim_boards.h
    src/communication/virtual/fluid_config.h
    src/communication/virtual/fluid_config.cpp
    src/communication/virtual/motion_profile.h
    src/communication/virtual/motion_profile.cpp
    src/communication/virtual/virtual_fluidnc.h
    src/communication/virtual/virtual_fluidnc.cpp
    src/communication/virtual/virtual_fluidnc_homing.cpp
    src/communication/virtual/virtual_fluidnc_motion.cpp
    src/communication/virtual/virtual_fluidnc_gcode.cpp

    # Robot backends
    src/robot/robot_backend.h
    src/robot/fluid_backend.h
    src/robot/fluid_backend.cpp

    # Execution system
    src/execution/gcode/gcode_streamer.h
    src/execution/gcode/gcode_streamer.cpp
    
    
    # GUI (minimal)
    # Lógica del robot sin ventana (conexión, JOG, homing, PARO, trabajos)
    src/app/robot_session.cpp
    src/app/robot_session.h
    src/app/laser_filter.h
    src/app/motion_tools.cpp
    src/app/motion_tools.h

    src/gui/style/app_style.cpp
    src/gui/style/app_style.h
    src/gui/widgets/main_window.cpp
    src/gui/widgets/real_pose_follower.cpp
    src/gui/widgets/real_pose_follower.h
    src/gui/widgets/log_panel.cpp
    src/gui/widgets/log_panel.h
    src/gui/widgets/safety_bar.cpp
    src/gui/widgets/safety_bar.h
    src/gui/widgets/notice.cpp
    src/gui/widgets/notice.h
    src/gui/widgets/fit_scroll_area.h
    src/gui/widgets/command_monitor_dialog.cpp
    src/gui/widgets/visualization_widget.cpp
    src/gui/panels/control_panel.cpp
    src/gui/panels/connection_widget.cpp
    src/gui/panels/connection_widget.h
    src/gui/panels/position_card.cpp
    src/gui/panels/position_card.h
    src/gui/panels/current_card.cpp
    src/gui/panels/current_card.h
    src/gui/panels/jog_widget.cpp
    src/gui/panels/jog_widget.h
    src/gui/panels/machine_widget.cpp
    src/gui/panels/machine_widget.h
    src/gui/panels/cam_panel.cpp
    src/gui/panels/goto_points_widget.cpp
    src/gui/panels/goto_points_widget.h
    # Secciones de control y Explorar (vista explosionada) de "Solo virtual"
    src/gui/sections/control_section.cpp
    src/gui/sections/control_section.h
    src/gui/sections/explore_panel.cpp
    src/gui/sections/explore_panel.h
    # Solo desarrollo: escenas fijas para capturas (--demo)
    src/gui/sections/capture_demo.cpp
    src/gui/sections/capture_demo.h
)

add_library(scara_app STATIC ${SOURCES})

# Main application
if(WIN32)
    add_executable(${PROJECT_NAME} WIN32 src/main_new.cpp)
else()
    add_executable(${PROJECT_NAME} src/main_new.cpp)
endif()
target_link_libraries(${PROJECT_NAME} PRIVATE scara_app)
target_compile_definitions(${PROJECT_NAME} PRIVATE SCARA_APP_VERSION="${SCARA_VERSION_LABEL}")

# Modelo 3D por piezas, dentro del ejecutable: una malla por pieza + catálogo
# (:/models/scara/parts/...)
file(GLOB SCARA_PART_MESHES CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/assets/models/scara/parts/*.stl")
qt_add_resources(scara_app "scara_parts"
    PREFIX "/models/scara/parts"
    BASE "${CMAKE_SOURCE_DIR}/assets/models/scara/parts"
    BIG_RESOURCES
    FILES ${SCARA_PART_MESHES} "${CMAKE_SOURCE_DIR}/assets/models/scara/parts/parts.json"
)

# Config de FluidNC para el simulador de "Solo virtual" (:/fluidnc/config_pcb_1cara.yaml)
qt_add_resources(scara_app "fluidnc_config"
    PREFIX "/fluidnc"
    BASE "${CMAKE_SOURCE_DIR}/config/fluidnc"
    FILES "${CMAKE_SOURCE_DIR}/config/fluidnc/config_pcb_1cara.yaml"
)

# Hoja de estilos única de la GUI (:/style/app.qss)
qt_add_resources(scara_app "app_style"
    PREFIX "/style"
    BASE "${CMAKE_SOURCE_DIR}/src/gui/style"
    FILES "${CMAKE_SOURCE_DIR}/src/gui/style/app.qss"
          "${CMAKE_SOURCE_DIR}/src/gui/style/arrow_up.svg"
          "${CMAKE_SOURCE_DIR}/src/gui/style/arrow_down.svg"
          "${CMAKE_SOURCE_DIR}/src/gui/style/arrow_up_disabled.svg"
          "${CMAKE_SOURCE_DIR}/src/gui/style/arrow_down_disabled.svg"
)

# Los perfiles se leen junto al ejecutable: se copian en cada compilación
add_custom_target(CopyProfiles ALL
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_SOURCE_DIR}/config" "$<TARGET_FILE_DIR:${PROJECT_NAME}>/config"
    VERBATIM
)
add_dependencies(CopyProfiles ${PROJECT_NAME})

# Include directories
target_include_directories(scara_app PUBLIC
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/common
    ${CMAKE_SOURCE_DIR}/src/profiles
    ${CMAKE_SOURCE_DIR}/src/gui
    ${CMAKE_SOURCE_DIR}/src/gui/widgets
    ${CMAKE_SOURCE_DIR}/src/gui/panels
    ${CMAKE_SOURCE_DIR}/src/control
    ${CMAKE_SOURCE_DIR}/src/control/safety
    ${CMAKE_SOURCE_DIR}/src/control/trajectory
    ${CMAKE_SOURCE_DIR}/src/cam
    ${CMAKE_SOURCE_DIR}/src/cam/core
    ${CMAKE_SOURCE_DIR}/src/cam/loaders
    ${CMAKE_SOURCE_DIR}/src/cam/generators
    ${CMAKE_SOURCE_DIR}/src/cam/exporters
    
    # Simulation structure
    ${CMAKE_SOURCE_DIR}/src/simulation
    ${CMAKE_SOURCE_DIR}/src/simulation/kinematics
    ${CMAKE_SOURCE_DIR}/src/simulation/trajectory
    ${CMAKE_SOURCE_DIR}/src/simulation/animation
    ${CMAKE_SOURCE_DIR}/src/simulation/visualization

    # Communication system
    ${CMAKE_SOURCE_DIR}/src/communication
    ${CMAKE_SOURCE_DIR}/src/communication/fluid
    ${CMAKE_SOURCE_DIR}/src/communication/transport

    # Robot backends
    ${CMAKE_SOURCE_DIR}/src/robot

    # Execution system
    ${CMAKE_SOURCE_DIR}/src/execution
)

# Link libraries
target_link_libraries(scara_app PUBLIC
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
    Qt6::SerialPort
    Qt6::Network
    Qt6::OpenGL
    Qt6::OpenGLWidgets
    opengl32
)

# Deploy Qt libraries
qt_generate_deploy_app_script(
    TARGET SCARAControlApp
    OUTPUT_SCRIPT deploy_script
    NO_UNSUPPORTED_PLATFORM_ERROR
)
install(SCRIPT ${deploy_script})
# icuuc.dll es de Windows (10 o posterior): se usa la de cada equipo, no una copia
install(CODE "file(REMOVE \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/bin/icuuc.dll\")")

# Install the executable and assets
install(TARGETS SCARAControlApp
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY config/ DESTINATION bin/config)
install(FILES packaging/LEEME.txt DESTINATION .)
# Los STL del brazo no se instalan sueltos: si están en assets/ al compilar,
# quedan DENTRO del ejecutable. No publicar un ZIP compilado con ellos.

# DLL de Visual C++ junto al ejecutable: no hace falta instalar nada
set(CMAKE_INSTALL_SYSTEM_RUNTIME_DESTINATION bin)
include(InstallRequiredSystemLibraries)

# ZIP: cpack -C Release (las variables van antes de include(CPack))
set(CPACK_GENERATOR "ZIP")
set(CPACK_PACKAGE_NAME "SCARA-Control-Studio")
set(CPACK_PACKAGE_VERSION "${SCARA_VERSION_LABEL}")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "SCARA arm control application")
set(CPACK_PACKAGE_VENDOR "NL-SCARA-L002")
include(CPack)

# --- Tests ---
enable_testing()

set(COMM_TEST_SOURCES
    tests/fakes/fake_fluidnc_transport.h
    tests/fakes/fake_fluidnc_transport.cpp
    tests/communication/test_deterministic_comm.cpp
    src/communication/deterministic_comm.h
    src/communication/deterministic_comm.cpp
    src/communication/comm_types.h
    src/communication/comm_events.h
    src/communication/fluid/fluid_protocol.h
    src/communication/fluid/fluid_protocol.cpp
    src/communication/fluid/fluid_parser.h
    src/communication/fluid/fluid_parser.cpp
    src/communication/transport/i_transport.h
    src/communication/transport/serial_transport.h
    src/communication/transport/serial_transport.cpp
)
add_executable(CommTests ${COMM_TEST_SOURCES})
target_include_directories(CommTests PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/communication
    ${CMAKE_SOURCE_DIR}/src/communication/fluid
    ${CMAKE_SOURCE_DIR}/src/communication/transport
)
target_link_libraries(CommTests Qt6::Core Qt6::SerialPort Qt6::Test)
add_test(NAME CommTests COMMAND CommTests)

set(TCP_TRANSPORT_TEST_SOURCES
    tests/communication/test_tcp_transport.cpp
    src/communication/transport/i_transport.h
    src/communication/transport/tcp_transport.h
    src/communication/transport/tcp_transport.cpp
)
add_executable(TcpTransportTests ${TCP_TRANSPORT_TEST_SOURCES})
target_include_directories(TcpTransportTests PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/communication
    ${CMAKE_SOURCE_DIR}/src/communication/transport
)
target_link_libraries(TcpTransportTests Qt6::Core Qt6::Network Qt6::Test)
add_test(NAME TcpTransportTests COMMAND TcpTransportTests)

set(GCODE_TEST_SOURCES
    tests/fakes/fake_robot_backend.h
    tests/execution/test_gcode_streamer.cpp
    src/execution/gcode/gcode_streamer.h
    src/execution/gcode/gcode_streamer.cpp
    src/robot/robot_backend.h
    src/communication/comm_types.h
    src/control/safety/gcode_validator.cpp
)
add_executable(GCodeStreamerTests ${GCODE_TEST_SOURCES})
target_include_directories(GCodeStreamerTests PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/robot
    ${CMAKE_SOURCE_DIR}/src/execution
    ${CMAKE_SOURCE_DIR}/src/communication
)
target_link_libraries(GCodeStreamerTests Qt6::Core Qt6::Test)
add_test(NAME GCodeStreamerTests COMMAND GCodeStreamerTests)

# Sin Qt: validación de límites del G-code
add_executable(GCodeValidatorTests
    tests/control/test_gcode_validator.cpp
    src/control/safety/gcode_validator.cpp
)
if(MSVC)
    target_compile_options(GCodeValidatorTests PRIVATE /utf-8)
endif()
add_test(NAME GCodeValidatorTests COMMAND GCodeValidatorTests)

# Sin Qt: el modelo 3D se mueve igual que la cinemática
add_executable(ScaraModelTests
    tests/simulation/test_scara_model.cpp
    src/simulation/visualization/scara_model.cpp
    src/simulation/kinematics/forward_kinematics.cpp
    src/simulation/kinematics/inverse_kinematics.cpp
)
target_include_directories(ScaraModelTests PRIVATE
    ${CMAKE_SOURCE_DIR}/src/simulation/visualization
    ${CMAKE_SOURCE_DIR}/src/simulation/kinematics
)
if(MSVC)
    target_compile_options(ScaraModelTests PRIVATE /utf-8)
endif()
add_test(NAME ScaraModelTests COMMAND ScaraModelTests)

# Sin Qt: cinemática con límites y planificador de trayectorias
add_executable(PathPlannerTests
    tests/motion/test_path_planner.cpp
    src/motion/path_planner.cpp
    src/motion/scara_kinematics.cpp
    src/simulation/kinematics/forward_kinematics.cpp
    src/simulation/kinematics/inverse_kinematics.cpp
)
target_include_directories(PathPlannerTests PRIVATE ${CMAKE_SOURCE_DIR}/src)
if(MSVC)
    target_compile_options(PathPlannerTests PRIVATE /utf-8)
endif()
add_test(NAME PathPlannerTests COMMAND PathPlannerTests)

set(IMAGE_PROCESSOR_TEST_SOURCES
    tests/cam/test_image_processor.cpp
    src/cam/core/contour.h
    src/cam/core/image_data.h
    src/cam/processors/image_processor.h
    src/cam/processors/image_processor.cpp
)
add_executable(ImageProcessorTests ${IMAGE_PROCESSOR_TEST_SOURCES})
target_include_directories(ImageProcessorTests PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/cam
    ${CMAKE_SOURCE_DIR}/src/cam/core
    ${CMAKE_SOURCE_DIR}/src/cam/processors
)
target_link_libraries(ImageProcessorTests Qt6::Core Qt6::Gui Qt6::Test)
add_test(NAME ImageProcessorTests COMMAND ImageProcessorTests)

set(CONTOUR_TEST_SOURCES
    tests/cam/test_contour.cpp
    src/cam/core/contour.h
)
add_executable(ContourTests ${CONTOUR_TEST_SOURCES})
target_include_directories(ContourTests PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/cam
    ${CMAKE_SOURCE_DIR}/src/cam/core
)
target_link_libraries(ContourTests Qt6::Core Qt6::Test)
add_test(NAME ContourTests COMMAND ContourTests)

set(RASTER_GENERATOR_TEST_SOURCES
    tests/cam/test_raster_generator.cpp
    src/cam/core/contour.h
    src/cam/core/image_data.h
    src/cam/core/toolpath.h
    src/cam/generators/raster_generator.h
    src/cam/generators/raster_generator.cpp
    src/common/constants.h
)
add_executable(RasterGeneratorTests ${RASTER_GENERATOR_TEST_SOURCES})
target_include_directories(RasterGeneratorTests PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/cam
    ${CMAKE_SOURCE_DIR}/src/cam/core
    ${CMAKE_SOURCE_DIR}/src/cam/generators
    ${CMAKE_SOURCE_DIR}/src/common
)
target_link_libraries(RasterGeneratorTests Qt6::Core Qt6::Gui Qt6::Test)
add_test(NAME RasterGeneratorTests COMMAND RasterGeneratorTests)

set(GCODE_EXPORTER_TEST_SOURCES
    tests/cam/test_gcode_exporter.cpp
    src/cam/exporters/gcode_exporter.h
    src/cam/exporters/gcode_exporter.cpp
    src/cam/core/toolpath_types.h
    src/simulation/kinematics/inverse_kinematics.h
    src/simulation/kinematics/inverse_kinematics.cpp
    src/simulation/kinematics/forward_kinematics.cpp
    src/motion/path_planner.cpp
    src/motion/scara_kinematics.cpp
    src/cam/exporters/plan_toolpath.h
    src/control/safety/gcode_validator.cpp
)
add_executable(GCodeExporterTests ${GCODE_EXPORTER_TEST_SOURCES})
target_include_directories(GCodeExporterTests PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/cam
    ${CMAKE_SOURCE_DIR}/src/cam/core
    ${CMAKE_SOURCE_DIR}/src/cam/exporters
    ${CMAKE_SOURCE_DIR}/src/simulation/kinematics
)
target_link_libraries(GCodeExporterTests Qt6::Core Qt6::Test)
add_test(NAME GCodeExporterTests COMMAND GCodeExporterTests)
# Ventana principal con el robot virtual (sin pantalla: plataforma offscreen)
# Modelo por piezas: parts.json, mallas y recursos del ejecutable
add_executable(ScaraPartsTests tests/simulation/test_scara_parts.cpp)
target_link_libraries(ScaraPartsTests PRIVATE scara_app Qt6::Test)
target_compile_definitions(ScaraPartsTests PRIVATE
    SCARA_ASSETS_DIR="${CMAKE_SOURCE_DIR}/assets/models/scara"
)
if(MSVC)
    target_compile_options(ScaraPartsTests PRIVATE /utf-8)
endif()
add_test(NAME ScaraPartsTests COMMAND ScaraPartsTests)

# Explorar: offsets, etiquetas, picking y encuadre (solo cálculo)
add_executable(ScaraExplodeTests tests/simulation/test_scara_explode.cpp)
target_link_libraries(ScaraExplodeTests PRIVATE scara_app Qt6::Test)
if(MSVC)
    target_compile_options(ScaraExplodeTests PRIVATE /utf-8)
endif()
add_test(NAME ScaraExplodeTests COMMAND ScaraExplodeTests)

# Vista previa del CAM: marco común imagen/trayectoria, encuadre y zoom
add_executable(CamPreviewTests tests/cam/test_cam_preview.cpp)
target_link_libraries(CamPreviewTests PRIVATE scara_app Qt6::Test)
if(MSVC)
    target_compile_options(CamPreviewTests PRIVATE /utf-8)
endif()
add_custom_command(TARGET CamPreviewTests POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:CamPreviewTests>/platforms"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:Qt6::QOffscreenIntegrationPlugin>"
            "$<TARGET_FILE_DIR:CamPreviewTests>/platforms/"
    VERBATIM
)
add_test(NAME CamPreviewTests COMMAND CamPreviewTests)
set_tests_properties(CamPreviewTests PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")

# RobotSession con un backend falso y reportes de FluidNC simulados
add_executable(RobotSessionTests tests/app/test_robot_session.cpp tests/fakes/fake_robot_backend.h)
target_link_libraries(RobotSessionTests PRIVATE scara_app Qt6::Test)
if(MSVC)
    target_compile_options(RobotSessionTests PRIVATE /utf-8)
endif()
add_test(NAME RobotSessionTests COMMAND RobotSessionTests)

# 3D que sigue el MPos real, suavizado solo en la vista
add_executable(PoseFollowTests tests/gui/test_pose_follow.cpp tests/fakes/fake_robot_backend.h)
target_link_libraries(PoseFollowTests PRIVATE scara_app Qt6::Test)
target_include_directories(PoseFollowTests PRIVATE ${CMAKE_SOURCE_DIR}/src)
if(MSVC)
    target_compile_options(PoseFollowTests PRIVATE /utf-8)
endif()
add_test(NAME PoseFollowTests COMMAND PoseFollowTests)

# RobotSession sobre el FluidNC simulado (reloj manual, sin puertos)
function(add_sim_session_test name source)
    add_executable(${name} ${source} tests/app/sim_session_harness.h)
    target_link_libraries(${name} PRIVATE scara_app Qt6::Test)
    target_include_directories(${name} PRIVATE ${CMAKE_SOURCE_DIR}/src)
    target_compile_definitions(${name} PRIVATE
        APP_FLUID_CONFIG_DIR="${CMAKE_SOURCE_DIR}/config/fluidnc"
        APP_FLUID_CONFIG_PATH="${CMAKE_SOURCE_DIR}/config/fluidnc/config_pcb_1cara.yaml")
    if(MSVC)
        target_compile_options(${name} PRIVATE /utf-8)
    endif()
    add_test(NAME ${name} COMMAND ${name})
endfunction()
add_sim_session_test(SimSessionNoPortsTests tests/app/test_sim_session_no_ports.cpp)
add_sim_session_test(SimSessionE2ETests tests/app/test_sim_session_e2e.cpp)

# FluidBackend: transporte fijo (simulador) o fábrica (robot físico)
add_executable(FluidBackendTests tests/robot/test_fluid_backend.cpp
                                 tests/fakes/fake_fluidnc_transport.h
                                 tests/fakes/fake_fluidnc_transport.cpp)
target_link_libraries(FluidBackendTests PRIVATE scara_app Qt6::Test)
target_include_directories(FluidBackendTests PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_compile_definitions(FluidBackendTests PRIVATE
    APP_FLUID_CONFIG_PATH="${CMAKE_SOURCE_DIR}/config/fluidnc/config_pcb_1cara.yaml")
if(MSVC)
    target_compile_options(FluidBackendTests PRIVATE /utf-8)
endif()
add_test(NAME FluidBackendTests COMMAND FluidBackendTests)

add_executable(MainWindowTests tests/gui/test_main_window.cpp tests/fakes/fake_robot_backend.h)
target_link_libraries(MainWindowTests PRIVATE scara_app Qt6::Test)
target_compile_definitions(MainWindowTests PRIVATE
    SCARA_PROFILES_DIR="${CMAKE_SOURCE_DIR}/config/profiles"
)
if(MSVC)
    target_compile_options(MainWindowTests PRIVATE /utf-8)
endif()
# La plataforma offscreen no viene en platforms/ (solo qwindows): se copia al compilar.
# Sin ella Qt abre un cuadro de error y la prueba se queda colgada.
add_custom_command(TARGET MainWindowTests POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:MainWindowTests>/platforms"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:Qt6::QOffscreenIntegrationPlugin>"
            "$<TARGET_FILE_DIR:MainWindowTests>/platforms/"
    VERBATIM
)
add_test(NAME MainWindowTests COMMAND MainWindowTests)
set_tests_properties(MainWindowTests PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")

# Tabla de alarmas (ALARM:n) contra firmware/FluidNC/src/Alarm.h, si el firmware está al lado
add_executable(FluidAlarmsTests tests/communication/test_fluid_alarms.cpp
                                src/communication/fluid/fluid_alarms.h)
target_include_directories(FluidAlarmsTests PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(FluidAlarmsTests PRIVATE Qt6::Core Qt6::Test)
target_compile_definitions(FluidAlarmsTests PRIVATE
    FLUIDNC_SRC_DIR="${CMAKE_SOURCE_DIR}/../../firmware/FluidNC/src"
)
if(MSVC)
    target_compile_options(FluidAlarmsTests PRIVATE /utf-8)
endif()
add_test(NAME FluidAlarmsTests COMMAND FluidAlarmsTests)

# FluidNC simulado (sección "Solo virtual"): copia de config_pcb_1cara.yaml y su lector
add_executable(FluidConfigTests tests/communication/test_fluid_config.cpp
                                src/communication/virtual/fluid_config.h
                                src/communication/virtual/fluid_config.cpp)
target_include_directories(FluidConfigTests PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(FluidConfigTests PRIVATE Qt6::Core Qt6::Test)
target_compile_definitions(FluidConfigTests PRIVATE
    FLUIDNC_DIR="${CMAKE_SOURCE_DIR}/../../firmware"
    APP_FLUID_CONFIG_DIR="${CMAKE_SOURCE_DIR}/config/fluidnc"
    APP_FLUID_CONFIG_PATH="${CMAKE_SOURCE_DIR}/config/fluidnc/config_pcb_1cara.yaml"
)
if(MSVC)
    target_compile_options(FluidConfigTests PRIVATE /utf-8)
endif()
add_test(NAME FluidConfigTests COMMAND FluidConfigTests)

# FluidNC simulado: perfil trapezoidal por eje y reloj inyectable
add_executable(MotionProfileTests tests/communication/test_motion_profile.cpp
                                  src/communication/virtual/sim_clock.h
                                  src/communication/virtual/fluid_config.h
                                  src/communication/virtual/fluid_config.cpp
                                  src/communication/virtual/motion_profile.h
                                  src/communication/virtual/motion_profile.cpp)
target_include_directories(MotionProfileTests PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(MotionProfileTests PRIVATE Qt6::Core Qt6::Test)
if(MSVC)
    target_compile_options(MotionProfileTests PRIVATE /utf-8)
endif()
add_test(NAME MotionProfileTests COMMAND MotionProfileTests)

# FluidNC simulado como ITransport (no abre puertos)
set(VIRTUAL_FLUIDNC_SOURCES
    src/communication/transport/i_transport.h
    src/communication/virtual/sim_clock.h
    src/communication/virtual/fluid_config.h
    src/communication/virtual/fluid_config.cpp
    src/communication/virtual/motion_profile.h
    src/communication/virtual/motion_profile.cpp
    src/communication/virtual/virtual_fluidnc.h
    src/communication/virtual/virtual_fluidnc.cpp
    src/communication/virtual/virtual_fluidnc_homing.cpp
    src/communication/virtual/virtual_fluidnc_motion.cpp
    src/communication/virtual/virtual_fluidnc_gcode.cpp
)
function(add_virtual_fluidnc_test name source)
    add_executable(${name} ${source} tests/communication/virtual_fluidnc_fixture.h
                           ${VIRTUAL_FLUIDNC_SOURCES})
    target_include_directories(${name} PRIVATE ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(${name} PRIVATE Qt6::Core Qt6::Test)
    target_compile_definitions(${name} PRIVATE
        APP_FLUID_CONFIG_DIR="${CMAKE_SOURCE_DIR}/config/fluidnc"
        APP_FLUID_CONFIG_PATH="${CMAKE_SOURCE_DIR}/config/fluidnc/config_pcb_1cara.yaml")
    if(MSVC)
        target_compile_options(${name} PRIVATE /utf-8)
    endif()
    add_test(NAME ${name} COMMAND ${name})
endfunction()
add_virtual_fluidnc_test(VirtualFluidNCProtocolTests tests/communication/test_virtual_fluidnc_protocol.cpp)
add_virtual_fluidnc_test(VirtualFluidNCHomingTests tests/communication/test_virtual_fluidnc_homing.cpp)
add_virtual_fluidnc_test(VirtualFluidNCCommandsTests tests/communication/test_virtual_fluidnc_commands.cpp)
add_virtual_fluidnc_test(VirtualFluidNCEstopTests tests/communication/test_virtual_fluidnc_estop.cpp)

# Solo para las pruebas: las DLL de Qt en el PATH, para que ctest funcione
# sin preparar la consola (el ejecutable de la app no cambia)
get_filename_component(QT_BIN_DIR "${Qt6Core_DIR}/../../../bin" ABSOLUTE)
get_property(ALL_TESTS DIRECTORY PROPERTY TESTS)
set_property(TEST ${ALL_TESTS} APPEND PROPERTY
    ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${QT_BIN_DIR}")
