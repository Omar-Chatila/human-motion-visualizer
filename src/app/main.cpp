#include "program.h"
#include "tests.h"

int main(int argc, char *argv[]) {
    Program::run(BENCHMARK);
    /*
    test_LCDFM();
    Program::run(ANALYSIS);
    Program::run(ENGINE);
    */
    return 0;
}
