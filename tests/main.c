#include "test.h"

int t_checks, t_failures;
const char *t_current = "";

void test_encoder_all(void);
void test_settings_all(void);
void test_gcode_all(void);
void test_planner_all(void);
void test_protocol_all(void);

int main(void)
{
    test_encoder_all();
    test_settings_all();
    test_gcode_all();
    test_planner_all();
    test_protocol_all();
    printf("\n%d checks, %d failures\n", t_checks, t_failures);
    return t_failures ? 1 : 0;
}
