#pragma once

#include "HotboxCustomConfig.h"

#include <QDialog>

#include <array>

class QComboBox;
class QLineEdit;
class QPushButton;

namespace muvui {

/// 轻量「自定义原版热盒」编辑对话框（独立解耦模块，方便后续整体移除）。
class HotboxCustomizeDialog : public QDialog {
    Q_OBJECT

public:
    explicit HotboxCustomizeDialog(const CustomHotboxConfig& initialConfig,
                                   QWidget* parent = nullptr);

    const CustomHotboxConfig& config() const { return config_; }
    bool resetRequested() const { return resetRequested_; }

private:
    struct DirectionRow {
        QComboBox* actionCombo = nullptr;
        QLineEdit* labelEdit = nullptr;
        QPushButton* subBtn = nullptr;
    };

    void loadGroupToUi(int groupIndex);
    void saveUiToGroup(int groupIndex);
    void editSubmenu(int dirIndex);
    void updateSubmenuButtonText(int dirIndex);

    CustomHotboxConfig config_;
    int currentGroupIndex_ = 0;
    bool updatingUi_ = false;
    bool resetRequested_ = false;

    QComboBox* groupCombo_ = nullptr;
    std::array<DirectionRow, 8> rows_{};
};

} // namespace muvui
