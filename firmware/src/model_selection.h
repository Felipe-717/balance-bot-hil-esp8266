#ifndef FIRMWARE_MODEL_SELECTION_H
#define FIRMWARE_MODEL_SELECTION_H

#include <stdint.h>

enum class TinyModel : uint8_t { twoD, threeD };
enum class ModelSelectionStatus : int { selected = 0, invalid = 1, unavailable = 3 };

struct ModelCommand {
    uint32_t sequence;
    TinyModel requested;
};

inline const char *modelName(TinyModel model) {
    return model == TinyModel::threeD ? "3D" : "2D";
}

inline bool parseModelCommand(const char *line, ModelCommand *command) {
    if (!line || !command || line[0] != 'M' || line[1] != ',') return false;
    const char *cursor = line + 2;
    if (*cursor < '0' || *cursor > '9') return false;

    uint32_t sequence = 0;
    do {
        const uint32_t digit = static_cast<uint32_t>(*cursor - '0');
        if (sequence > (UINT32_MAX - digit) / 10) return false;
        sequence = sequence * 10 + digit;
        ++cursor;
    } while (*cursor >= '0' && *cursor <= '9');
    if (*cursor++ != ',') return false;

    TinyModel requested;
    if (cursor[0] == '2' && cursor[1] == 'D') requested = TinyModel::twoD;
    else if (cursor[0] == '3' && cursor[1] == 'D') requested = TinyModel::threeD;
    else return false;
    cursor += 2;
    if (*cursor == '\r') ++cursor;
    if (*cursor != '\0') return false;

    command->sequence = sequence;
    command->requested = requested;
    return true;
}

inline ModelSelectionStatus selectModel(TinyModel requested, bool threeDAvailable,
                                         TinyModel *active) {
    if (!active) return ModelSelectionStatus::invalid;
    if (requested == TinyModel::twoD) {
        *active = TinyModel::twoD;
        return ModelSelectionStatus::selected;
    }
    if (!threeDAvailable) return ModelSelectionStatus::unavailable;
    *active = TinyModel::threeD;
    return ModelSelectionStatus::selected;
}

#endif
