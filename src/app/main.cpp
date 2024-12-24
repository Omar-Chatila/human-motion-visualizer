#include "program.h"
#include "tests.h"

int main(int argc, char *argv[]) {
    Program::run(ENGINE);
    /*
    Program::run(BENCHMARK);
    test_LCDFM();
    Program::run(ANALYSIS);
    */
    return 0;
}
