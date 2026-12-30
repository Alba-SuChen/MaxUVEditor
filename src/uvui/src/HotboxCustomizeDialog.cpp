#include "HotboxCustomizeDialog.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QVBoxLayout>

#include <cmath>

namespace muvui {

namespace {

void populateActionCombo(QComboBox* combo, bool allowEmpty)
{
    combo->clear();
    if (allowEmpty) {
        combo->addItem(QString::fromUtf8("（无）"), QString());
    }
    for (const HotboxActionOption& opt : hotboxActionCatalog()) {
        const QString text = QString::fromUtf8("[%1] %2 (%3)")
                                 .arg(opt.category, opt.defaultLabel, opt.actionId);
        combo->addItem(text, opt.actionId);
    }
}

void selectActionInCombo(QComboBox* combo, const QString& actionId, const QString& fallbackLabel)
{
    if (actionId.isEmpty()) {
        combo->setCurrentIndex(0);
        return;
    }
    const int idx = combo->findData(actionId);
    if (idx >= 0) {
        combo->setCurrentIndex(idx);
        return;
    }
    const QString text = QString::fromUtf8("[自定义] %1 (%2)")
                             .arg(fallbackLabel.isEmpty() ? actionId : fallbackLabel, actionId);
    combo->addItem(text, actionId);
    combo->setCurrentIndex(combo->count() - 1);
}

QString defaultLabelForAction(const QString& actionId)
{
    for (const HotboxActionOption& opt : hotboxActionCatalog()) {
        if (opt.actionId == actionId) {
            return opt.defaultLabel;
        }
    }
    return actionId;
}

class HotboxSubmenuEditDialog : public QDialog {
public:
    HotboxSubmenuEditDialog(const QString& parentDirName,
                            const std::vector<CustomHotboxLeaf>& initialLeaves,
                            QWidget* parent)
        : QDialog(parent)
    {
        setWindowTitle(QString::fromUtf8("编辑二级子菜单 · %1").arg(parentDirName));
        setMinimumWidth(480);

        auto* lay = new QVBoxLayout(this);
        auto* tip = new QLabel(
            QString::fromUtf8("为该方向配置二级径向子菜单项（选「（无）」即不启用该二级方向）："), this);
        tip->setWordWrap(true);
        lay->addWidget(tip);

        auto* grid = new QGridLayout();
        grid->setHorizontalSpacing(8);
        grid->setVerticalSpacing(6);
        grid->addWidget(new QLabel(QString::fromUtf8("二级方向"), this), 0, 0);
        grid->addWidget(new QLabel(QString::fromUtf8("触发动作"), this), 0, 1);
        grid->addWidget(new QLabel(QString::fromUtf8("显示标签"), this), 0, 2);

        const auto& angles = hotboxStandardAngles();
        for (int i = 0; i < 8; ++i) {
            const float ang = angles[static_cast<std::size_t>(i)];
            auto* dirLbl = new QLabel(
                QString::fromUtf8("%1 (%2°)").arg(hotboxDirectionName(ang)).arg(static_cast<int>(ang)), this);
            auto* combo = new QComboBox(this);
            populateActionCombo(combo, true);
            auto* edit = new QLineEdit(this);
            edit->setPlaceholderText(QString::fromUtf8("留空使用默认名称"));

            for (const CustomHotboxLeaf& leaf : initialLeaves) {
                if (std::fabs(leaf.angleDeg - ang) < 1.0f) {
                    selectActionInCombo(combo, leaf.actionId, leaf.label);
                    edit->setText(leaf.label);
                    break;
                }
            }

            QObject::connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
                             [combo, edit](int) {
                                 const QString act = combo->currentData().toString();
                                 if (act.isEmpty()) {
                                     edit->clear();
                                 } else {
                                     edit->setText(defaultLabelForAction(act));
                                 }
                             });

            grid->addWidget(dirLbl, i + 1, 0);
            grid->addWidget(combo, i + 1, 1);
            grid->addWidget(edit, i + 1, 2);
            combos_[static_cast<std::size_t>(i)] = combo;
            edits_[static_cast<std::size_t>(i)] = edit;
        }
        grid->setColumnStretch(1, 3);
        grid->setColumnStretch(2, 2);
        lay->addLayout(grid);

        auto* btnRow = new QHBoxLayout();
        auto* clearBtn = new QPushButton(QString::fromUtf8("清空全部二级项"), this);
        QObject::connect(clearBtn, &QPushButton::clicked, this, [this]() {
            for (int i = 0; i < 8; ++i) {
                combos_[static_cast<std::size_t>(i)]->setCurrentIndex(0);
                edits_[static_cast<std::size_t>(i)]->clear();
            }
        });
        btnRow->addWidget(clearBtn);
        btnRow->addStretch(1);

        auto* okBtn = new QPushButton(QString::fromUtf8("确定"), this);
        auto* cancelBtn = new QPushButton(QString::fromUtf8("取消"), this);
        okBtn->setDefault(true);
        QObject::connect(okBtn, &QPushButton::clicked, this, &QDialog::accept);
        QObject::connect(cancelBtn, &QPushButton::clicked, this, &QDialog::reject);
        btnRow->addWidget(cancelBtn);
        btnRow->addWidget(okBtn);
        lay->addLayout(btnRow);
    }

    std::vector<CustomHotboxLeaf> resultLeaves() const
    {
        std::vector<CustomHotboxLeaf> out;
        const auto& angles = hotboxStandardAngles();
        for (int i = 0; i < 8; ++i) {
            const QString act = combos_[static_cast<std::size_t>(i)]->currentData().toString().trimmed();
            if (act.isEmpty()) {
                continue;
            }
            QString lbl = edits_[static_cast<std::size_t>(i)]->text().trimmed();
            if (lbl.isEmpty()) {
                lbl = defaultLabelForAction(act);
            }
            CustomHotboxLeaf leaf;
            leaf.angleDeg = angles[static_cast<std::size_t>(i)];
            leaf.actionId = act;
            leaf.label = lbl;
            out.push_back(std::move(leaf));
        }
        return out;
    }

private:
    std::array<QComboBox*, 8> combos_{};
    std::array<QLineEdit*, 8> edits_{};
};

} // namespace

HotboxCustomizeDialog::HotboxCustomizeDialog(const CustomHotboxConfig& initialConfig, QWidget* parent)
    : QDialog(parent), config_(initialConfig)
{
    setWindowTitle(QString::fromUtf8("自定义原版右键热盒"));
    setMinimumWidth(620);

    auto* mainLay = new QVBoxLayout(this);
    mainLay->setSpacing(10);

    auto* topRow = new QHBoxLayout();
    topRow->addWidget(new QLabel(QString::fromUtf8("编辑分组："), this));
    groupCombo_ = new QComboBox(this);
    groupCombo_->addItem(QString::fromUtf8("纯右键（Default）"), 0);
    groupCombo_->addItem(QString::fromUtf8("Ctrl+右键"), 1);
    groupCombo_->addItem(QString::fromUtf8("Shift+右键"), 2);
    groupCombo_->addItem(QString::fromUtf8("Alt+右键"), 3);
    topRow->addWidget(groupCombo_, 1);
    mainLay->addLayout(topRow);

    auto* hintLbl = new QLabel(
        QString::fromUtf8("仅作用于「热盒:原版」（方案 1），配置独立保存到 hotbox_custom.json；支持为任意方向挂载二级子菜单。"),
        this);
    hintLbl->setWordWrap(true);
    hintLbl->setStyleSheet(QStringLiteral("color: #A8B0BA; font-size: 11px;"));
    mainLay->addWidget(hintLbl);

    auto* grid = new QGridLayout();
    grid->setHorizontalSpacing(8);
    grid->setVerticalSpacing(6);
    grid->addWidget(new QLabel(QString::fromUtf8("方向"), this), 0, 0);
    grid->addWidget(new QLabel(QString::fromUtf8("动作 (Action)"), this), 0, 1);
    grid->addWidget(new QLabel(QString::fromUtf8("显示标签"), this), 0, 2);
    grid->addWidget(new QLabel(QString::fromUtf8("二级子菜单"), this), 0, 3);

    const auto& angles = hotboxStandardAngles();
    for (int i = 0; i < 8; ++i) {
        const float ang = angles[static_cast<std::size_t>(i)];
        auto* dirLbl = new QLabel(
            QString::fromUtf8("%1 (%2°)").arg(hotboxDirectionName(ang)).arg(static_cast<int>(ang)), this);
        auto* combo = new QComboBox(this);
        populateActionCombo(combo, false);
        auto* edit = new QLineEdit(this);
        auto* subBtn = new QPushButton(QString::fromUtf8("子菜单 (0)"), this);

        QObject::connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
                         [this, i](int) {
                             if (updatingUi_) {
                                 return;
                             }
                             const QString act = rows_[static_cast<std::size_t>(i)].actionCombo->currentData().toString();
                             if (!act.isEmpty()) {
                                 rows_[static_cast<std::size_t>(i)].labelEdit->setText(defaultLabelForAction(act));
                             }
                         });
        QObject::connect(subBtn, &QPushButton::clicked, this, [this, i]() { editSubmenu(i); });

        grid->addWidget(dirLbl, i + 1, 0);
        grid->addWidget(combo, i + 1, 1);
        grid->addWidget(edit, i + 1, 2);
        grid->addWidget(subBtn, i + 1, 3);

        rows_[static_cast<std::size_t>(i)] = {combo, edit, subBtn};
    }
    grid->setColumnStretch(1, 3);
    grid->setColumnStretch(2, 2);
    mainLay->addLayout(grid);

    auto* bottomRow = new QHBoxLayout();
    auto* resetBtn = new QPushButton(QString::fromUtf8("恢复默认"), this);
    QObject::connect(resetBtn, &QPushButton::clicked, this, [this]() {
        config_ = defaultOriginalHotboxConfig();
        resetRequested_ = true;
        loadGroupToUi(currentGroupIndex_);
    });
    bottomRow->addWidget(resetBtn);
    bottomRow->addStretch(1);

    auto* cancelBtn = new QPushButton(QString::fromUtf8("取消"), this);
    auto* saveBtn = new QPushButton(QString::fromUtf8("保存生效"), this);
    saveBtn->setDefault(true);
    QObject::connect(cancelBtn, &QPushButton::clicked, this, &QDialog::reject);
    QObject::connect(saveBtn, &QPushButton::clicked, this, [this]() {
        saveUiToGroup(currentGroupIndex_);
        accept();
    });
    bottomRow->addWidget(cancelBtn);
    bottomRow->addWidget(saveBtn);
    mainLay->addLayout(bottomRow);

    QObject::connect(groupCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
                     [this](int idx) {
                         if (idx < 0 || idx >= 4 || idx == currentGroupIndex_) {
                             return;
                         }
                         saveUiToGroup(currentGroupIndex_);
                         currentGroupIndex_ = idx;
                         loadGroupToUi(currentGroupIndex_);
                     });

    loadGroupToUi(0);
}

void HotboxCustomizeDialog::loadGroupToUi(int groupIndex)
{
    if (groupIndex < 0 || groupIndex >= 4) {
        return;
    }
    updatingUi_ = true;
    const CustomHotboxGroup& grp = config_.groups[static_cast<std::size_t>(groupIndex)];
    for (int i = 0; i < 8; ++i) {
        const CustomHotboxItem& item = grp.items[static_cast<std::size_t>(i)];
        DirectionRow& row = rows_[static_cast<std::size_t>(i)];
        selectActionInCombo(row.actionCombo, item.actionId, item.label);
        row.labelEdit->setText(item.label);
        updateSubmenuButtonText(i);
    }
    updatingUi_ = false;
}

void HotboxCustomizeDialog::saveUiToGroup(int groupIndex)
{
    if (groupIndex < 0 || groupIndex >= 4) {
        return;
    }
    CustomHotboxGroup& grp = config_.groups[static_cast<std::size_t>(groupIndex)];
    for (int i = 0; i < 8; ++i) {
        CustomHotboxItem& item = grp.items[static_cast<std::size_t>(i)];
        const DirectionRow& row = rows_[static_cast<std::size_t>(i)];
        const QString act = row.actionCombo->currentData().toString().trimmed();
        if (!act.isEmpty()) {
            item.actionId = act;
        }
        const QString lbl = row.labelEdit->text().trimmed();
        item.label = lbl.isEmpty() ? defaultLabelForAction(item.actionId) : lbl;
    }
}

void HotboxCustomizeDialog::editSubmenu(int dirIndex)
{
    if (dirIndex < 0 || dirIndex >= 8) {
        return;
    }
    saveUiToGroup(currentGroupIndex_);
    CustomHotboxItem& item =
        config_.groups[static_cast<std::size_t>(currentGroupIndex_)].items[static_cast<std::size_t>(dirIndex)];
    HotboxSubmenuEditDialog dlg(hotboxDirectionName(item.angleDeg), item.subItems, this);
    if (dlg.exec() == QDialog::Accepted) {
        item.subItems = dlg.resultLeaves();
        resetRequested_ = false;
        updateSubmenuButtonText(dirIndex);
    }
}

void HotboxCustomizeDialog::updateSubmenuButtonText(int dirIndex)
{
    if (dirIndex < 0 || dirIndex >= 8) {
        return;
    }
    const CustomHotboxItem& item =
        config_.groups[static_cast<std::size_t>(currentGroupIndex_)].items[static_cast<std::size_t>(dirIndex)];
    rows_[static_cast<std::size_t>(dirIndex)].subBtn->setText(
        QString::fromUtf8("子菜单 (%1)").arg(item.subItems.size()));
}

} // namespace muvui
