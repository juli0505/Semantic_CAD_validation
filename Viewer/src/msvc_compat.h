#pragma once
// Shim for stdext::make_checked_array_iterator removed in MSVC 14.50+
// Qt 5.15 qvector.h references it; this provides a no-op passthrough.
#ifdef _MSC_VER
#if _MSC_VER >= 1950
namespace stdext {
    template <typename Iterator>
    Iterator make_checked_array_iterator(Iterator it, size_t) { return it; }
    template <typename Iterator>
    Iterator make_checked_array_iterator(Iterator it, size_t, size_t) { return it; }
}
#endif
#endif
