#include "UvStateStore.h"

#include <strclass.h>

namespace muvmax {

const TCHAR* const kUvMarkersPropKey = _T("muv_uv_markers");

std::string readNodeUvMarkers(INode* node)
{
    if (!node) {
        return std::string();
    }
    MSTR buf;
    if (!node->GetUserPropString(kUvMarkersPropKey, buf)) {
        return std::string();
    }
    const CStr acp = buf.ToCStr();
    return std::string(acp.data(), static_cast<std::size_t>(acp.Length()));
}

bool writeNodeUvMarkers(INode* node, const std::string& payload)
{
    if (!node) {
        return false;
    }
    const MSTR value = MSTR::FromACP(payload.c_str(), payload.size());
    node->SetUserPropString(kUvMarkersPropKey, value);
    return true;
}

} // namespace muvmax
