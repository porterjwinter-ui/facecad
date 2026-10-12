// Keeping the kernel on a lead.
//
// OCCT can take minutes over an operation, or never finish it. Two things
// are done about that, and both pass through here:
//
//  * a stop flag, raised by the document's time limit, which every long
//    kernel operation is given the means to see (kernelProgress()). An
//    operation that sees it gives up cleanly, with its own data intact;
//
//  * one way of joining same-surface faces (unifySafely()) that does not
//    take the unifier's word for its own result.
#pragma once
#include <Message_ProgressRange.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopoDS_Shape.hxx>
#include <atomic>
#include <csignal>

namespace fc {

// Raised when the operation in hand has run past its time; lowered when the
// next one starts. Written from a signal handler, hence the type.
#if defined(__linux__)
extern volatile std::sig_atomic_t gKernelStop;
#else
// Not Linux: there it is raised by another thread instead (the watchdog's
// clock, Document.cpp), and a flag two threads share is an atomic. It reads
// and is set the same way.
extern std::atomic<int> gKernelStop;
#endif

// What to hand a kernel algorithm that takes a progress range -- every
// BRepBuilderAPI_MakeShape::Build() does, and the booleans' constructors. It
// reports nothing; it is there so the algorithm asks "should I go on?" as it
// works, and is told no once the stop flag is up.
Message_ProgressRange kernelProgress();

// Called once on a thread, other than the first, before the kernel is used on
// it (an application's worker that rebuilds, see Document::setBuildRunner):
// what OCCT's signal handling needs set for each thread is set for this one.
void prepareKernelThread();

// Faces lying on one surface joined into one -- when that comes out sound.
// OCCT's unifier returns an invalid solid, or crashes, on round faces that
// close up into a full turn (half a ring mirrored into a ring), and damages
// the shape it was given while doing so. So it is tried on a copy first
// wherever there are curved faces; if the copy does not come out valid, `s`
// stands untouched, with its extra edges, and `u.History()` says nothing
// changed. With `flatOnly`, curved faces are left out of it altogether.
TopoDS_Shape unifySafely(const TopoDS_Shape& s, ShapeUpgrade_UnifySameDomain& u, bool flatOnly = false);

}  // namespace fc
