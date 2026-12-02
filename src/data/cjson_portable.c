/* Reuse the exact shared cJSON implementation. FisiCs currently miscompiles
 * print()'s array-of-one printbuffer; the scalar PrintBuffered path is already
 * used by Ball documents/control. Preserve the public cJSON print API for the
 * shared scene compiler without copying serializer logic or changing shared C.
 */
#define cJSON_Print BallUnusedDefaultJSONPrint
#define cJSON_PrintUnformatted BallUnusedDefaultJSONPrintUnformatted
#include "cJSON.c"
#undef cJSON_Print
#undef cJSON_PrintUnformatted
CJSON_PUBLIC(char *) cJSON_Print(const cJSON *item)
{
    return cJSON_PrintBuffered(item, 256, true);
}
CJSON_PUBLIC(char *) cJSON_PrintUnformatted(const cJSON *item)
{
    return cJSON_PrintBuffered(item, 256, false);
}
