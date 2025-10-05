#include "Simulation.h"
#include <iostream>
#include <cstdlib>
#include <ctime>

int main(int argc, char* argv[]) {
    // 랜덤 시드 초기화
    std::srand(static_cast<unsigned int>(std::time(nullptr)));
    
    std::cout << "===========================================\n";
    std::cout << "  Particle Simulation System v1.0\n";
    std::cout << "===========================================\n\n";
    
    // 시뮬레이션 설정
    SimulationConfig config;
    config.window_width = 800;
    config.window_height = 600;
    config.target_fps = 60;
    config.initial_particle_count = 500;
    config.initial_mode = SimulationMode::GRAVITY;
    config.show_stats = true;
    config.show_trails = false;
    config.paused = false;
    config.time_scale = 1.0;
    
    // 명령줄 인자 처리
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        
        if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: " << argv[0] << " [options]\n";
            std::cout << "\nOptions:\n";
            std::cout << "  --width <n>      Set window width (default: 800)\n";
            std::cout << "  --height <n>     Set window height (default: 600)\n";
            std::cout << "  --particles <n>  Set initial particle count (default: 500)\n";
            std::cout << "  --fps <n>        Set target FPS (default: 60)\n";
            std::cout << "  --mode <name>    Set initial mode:\n";
            std::cout << "                   gravity, attraction, repulsion, vortex, fluid, electro\n";
            std::cout << "  --help, -h       Show this help message\n";
            return 0;
        }
        else if (arg == "--width" && i + 1 < argc) {
            config.window_width = std::atoi(argv[++i]);
        }
        else if (arg == "--height" && i + 1 < argc) {
            config.window_height = std::atoi(argv[++i]);
        }
        else if (arg == "--particles" && i + 1 < argc) {
            config.initial_particle_count = std::atoi(argv[++i]);
        }
        else if (arg == "--fps" && i + 1 < argc) {
            config.target_fps = std::atoi(argv[++i]);
        }
        else if (arg == "--mode" && i + 1 < argc) {
            std::string mode = argv[++i];
            if (mode == "gravity") config.initial_mode = SimulationMode::GRAVITY;
            else if (mode == "attraction") config.initial_mode = SimulationMode::ATTRACTION;
            else if (mode == "repulsion") config.initial_mode = SimulationMode::REPULSION;
            else if (mode == "vortex") config.initial_mode = SimulationMode::VORTEX;
            else if (mode == "fluid") config.initial_mode = SimulationMode::FLUID;
            else if (mode == "electro") config.initial_mode = SimulationMode::ELECTRO;
            else {
                std::cerr << "Unknown mode: " << mode << "\n";
                return 1;
            }
        }
    }
    
    // 시뮬레이션 생성 및 초기화
    Simulation simulation(config);
    
    if (!simulation.initialize()) {
        std::cerr << "Failed to initialize simulation!\n";
        return 1;
    }
    
    // 시뮬레이션 실행
    try {
        simulation.run();
    }
    catch (const std::exception& e) {
        std::cerr << "Error during simulation: " << e.what() << "\n";
        return 1;
    }
    
    std::cout << "\nSimulation finished successfully!\n";
    std::cout << "===========================================\n";
    
    return 0;
}

