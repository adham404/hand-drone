#include <stdio.h>
#include "test.h"

int g_checks = 0, g_failures = 0;
int test_mapping(void);
int test_protocol(void);
int test_fusion(void);
int test_link(void);

int main(void) {
  printf("mapping (spec/fixtures/control-mapping.json)\n"); test_mapping();
  printf("protocol (spec/protocol.md)\n"); test_protocol();
  printf("fusion\n"); test_fusion();
  printf("link logic\n"); test_link();
  printf("\n%d checks, %d failed\n", g_checks, g_failures);
  return g_failures ? 1 : 0;
}
