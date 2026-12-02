from hw import HW
def addressof(obj):
    return HW.addressof(obj)

def bytearray_at(addr, size):
    """A view of size bytes at addr, inside a buffer addressof() has placed (like MicroPython, it holds no
    reference that keeps the buffer alive: here the region table does)."""
    o, off = HW._find(addr)
    assert o is not None and off + size <= len(o), "bytearray_at(0x%x, %d) outside any buffer" % (addr, size)
    return memoryview(o)[off:off + size]
