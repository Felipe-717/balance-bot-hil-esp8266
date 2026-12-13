#include <cassert>
#include <cstdint>

#include "../src/model_selection.h"

int main() {
    TinyModel active = TinyModel::twoD;
    assert(active == TinyModel::twoD);

    ModelCommand command = {};
    assert(parseModelCommand("M,1,2D", &command));
    assert(command.sequence == 1 && command.requested == TinyModel::twoD);
    assert(selectModel(command.requested, false, &active) == ModelSelectionStatus::selected);
    assert(active == TinyModel::twoD);

    assert(parseModelCommand("M,4294967295,3D\r", &command));
    assert(command.sequence == UINT32_MAX && command.requested == TinyModel::threeD);
    assert(selectModel(command.requested, false, &active) == ModelSelectionStatus::unavailable);
    assert(active == TinyModel::twoD);
    assert(selectModel(command.requested, true, &active) == ModelSelectionStatus::selected);
    assert(active == TinyModel::threeD);

    assert(parseModelCommand("M,7,2D", &command));
    assert(selectModel(command.requested, true, &active) == ModelSelectionStatus::selected);
    assert(active == TinyModel::twoD);

    assert(!parseModelCommand("M,-1,3D", &command));
    assert(!parseModelCommand("M,4294967296,3D", &command));
    assert(!parseModelCommand("M,1,4D", &command));
    assert(!parseModelCommand("M,1,3D,extra", &command));
    assert(!parseModelCommand("M,,2D", &command));
    assert(!parseModelCommand("S,1,0,0,0,0", &command));
    assert(modelName(TinyModel::twoD)[0] == '2');
    assert(modelName(TinyModel::threeD)[0] == '3');
}
