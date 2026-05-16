#include "TrackingV3/Runner/TrackingV3ContractRunnerCli.h"

#include <iostream>

int main(int argc, char** argv)
{
    return aidite::slam::tracking_v3::runTrackingV3ContractRunnerCli(argc,
                                                                     const_cast<const char* const*>(argv),
                                                                     std::cout,
                                                                     std::cerr);
}
