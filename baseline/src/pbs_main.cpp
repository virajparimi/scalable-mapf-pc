#include "BaselineRun.h"
#include "PBS.h"

int main(int argc, char** argv)
{
    return run_baseline<PBS>(argc, argv, "PBS-PC", [](const Instance& instance, int screen) {
        return std::unique_ptr<PBS>(new PBS(instance, screen, PathCostFunction::SumOfLoss));
    });
}
