// SPDX-License-Identifier: BSD-3-Clause
#include "flight_params.hpp"
#include <filesystem>
#include <iostream>
#include <stdexcept>
int main(int argc,char** argv) {
    try {
        if(argc!=3) throw std::runtime_error("Expected configuration path and temporary directory");
        std::ifstream input(argv[1]);
        nlohmann::json base; input>>base;
        _flight_params_::FlightConfigReader reader;
        auto read=[&](const nlohmann::json& j) {
            auto path=std::filesystem::path(argv[2])/"flight_config_test.json";
            { std::ofstream out(path); out<<j; }
            return reader.readFlightConfig(path.string());
        };
        unsigned checks=0;
        auto require=[&](bool condition) { ++checks; if(!condition) throw std::runtime_error("configuration assertion"); };
        auto current=read(base);
        require(current.odometry_initialization.control_frame=="auto");
        require(current.odometry_initialization.min_samples==20);
        require(current.odometry_initialization.stable_window_s==1.);
        auto legacy=base; legacy.erase("OdometryInitialization");
        require(read(legacy).odometry_initialization.min_samples==20);
        for(const char* mode:{"world","startup_heading"}) {
            auto j=base; j["OdometryInitialization"]["control_frame"]=mode;
            require(read(j).odometry_initialization.control_frame==mode);
        }
        for(int kind=0;kind<5;++kind) {
            auto j=base;
            if(kind==0) j["OdometryInitialization"]["control_frame"]="typo";
            if(kind==1) j["OdometryInitialization"]["trajectory_frame"]="world";
            if(kind==2) j["OdometryInitialization"]["min_samples"]=-1;
            if(kind==3) j["OdometryInitialization"]["odometry_timeout_s"]=0.;
            if(kind==4) j["OdometryInitialization"]["stable_window_s"]=.01;
            bool caught=false;
            try { (void)read(j); } catch(const std::invalid_argument&) { caught=true; }
            require(caught);
        }
        std::cout<<"PASS actual configuration reader: "<<checks<<" checks\n";
    } catch(const std::exception& e) {
        std::cerr<<"FAIL configuration reader: "<<e.what()<<'\n'; return 1;
    }
}
