#ifndef TINYML_MODEL_HEADER
#define TINYML_MODEL_HEADER "modelo_tinyml.h"
#endif
#ifndef TINYML_PREDICT_NAME
#define TINYML_PREDICT_NAME tinyml_predict
#endif

#include TINYML_MODEL_HEADER

/* Entrada: metros, metros/s, radianes, radianes/s. Salida: fuerza en N. */
float TINYML_PREDICT_NAME(const float state[4]) {
    float output = B2;
    for (int j = 0; j < 16; ++j) {
        float hidden = B1[j];
        for (int i = 0; i < 4; ++i) {
            hidden += (state[i] / SCALE[i]) * W1[i][j];
        }
        if (hidden > 0.0f) output += hidden * W2[j];
    }
    output *= 10.0f;
    if (output > 10.0f) return 10.0f;
    if (output < -10.0f) return -10.0f;
    return output;
}
