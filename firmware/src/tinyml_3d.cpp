#if ENABLE_TINYML_3D
#define TINYML_MODEL_HEADER "webots/modelo_tinyml_3d.h"
#define TINYML_PREDICT_NAME tinyml_predict_3d
#define SCALE SCALE_3D
#define W1 W1_3D
#define B1 B1_3D
#define W2 W2_3D
#define B2 B2_3D
#include "../../tinyml.c"
#undef B2
#undef W2
#undef B1
#undef W1
#undef SCALE
#undef TINYML_PREDICT_NAME
#undef TINYML_MODEL_HEADER
#endif
