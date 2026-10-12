#include "Watch.hpp"
#include "Identity.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <TopExp_Explorer.hxx>
#include <Message_ProgressIndicator.hxx>
#include <OSD.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>

namespace fc {

#if defined(__linux__)
volatile std::sig_atomic_t gKernelStop = 0;
#else
std::atomic<int> gKernelStop{0};   // set from the watchdog's own thread there: see Watch.hpp
#endif

namespace {
class StopWatch : public Message_ProgressIndicator {
public:
  Standard_Boolean UserBreak() override { return gKernelStop != 0; }
  void Show(const Message_ProgressScope&, const Standard_Boolean) override {}
  DEFINE_STANDARD_RTTI_INLINE(StopWatch, Message_ProgressIndicator)
};
}  // namespace

Message_ProgressRange kernelProgress() {
  static thread_local Handle(StopWatch) watch = new StopWatch();
  return watch->Start();
}

// The handlers themselves (sigaction) are the process's and were set on the
// first thread (Document.cpp, OSD::SetSignal). What is a thread's own is its
// floating-point traps -- off, as there -- and, where the platform has one, its
// translator of structured exceptions. A signal raised by this thread's own
// code (a bad access inside the kernel) is delivered to this thread, and
// OCCT finds the OCC_CATCH_SIGNALS to jump to by the thread it is on.
void prepareKernelThread() {
  OSD::SetThreadLocalSignal(OSD::SignalMode(), Standard_False);
}

TopoDS_Shape unifySafely(const TopoDS_Shape& given, ShapeUpgrade_UnifySameDomain& u, bool flatOnly) {
  if (given.IsNull()) return given;
  // The unifier is handed the faces in the order of where they are. Which
  // faces it joins depends on the order it comes to them in -- of three on
  // one surface it may join two and then be unable to add the third -- and
  // the order a boolean leaves them in differs from one build to the next:
  // the same mirror came out with 211, 212, 213 or 214 faces.
  const TopoDS_Shape s = setInOrder(given);
  // Which faces are left as they are: every curved one when only flat faces
  // are wanted, and the faces of a ball always -- joining two halves of a
  // ball into one face is where the unifier does not return at all but
  // crashes, and a ball in two halves is a perfectly good ball.
  auto setUp = [&](ShapeUpgrade_UnifySameDomain& un, const TopoDS_Shape& shape) {
    un.Initialize(shape, Standard_True, Standard_True, Standard_True);
    TopTools_IndexedDataMapOfShapeListOfShape facesOf;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, facesOf);
    for (int i = 1; i <= facesOf.Extent(); ++i) {
      bool keep = false;
      for (TopTools_ListOfShape::Iterator it(facesOf(i)); it.More() && !keep; it.Next()) {
        const GeomAbs_SurfaceType t = BRepAdaptor_Surface(TopoDS::Face(it.Value())).GetType();
        keep = flatOnly ? t != GeomAbs_Plane : t == GeomAbs_Sphere;
      }
      if (keep) un.KeepShape(facesOf.FindKey(i));
    }
  };
  auto prepare = [&] { setUp(u, s); };
  // The unifier does not only return a bad result when it goes wrong: it
  // leaves the shape it was given damaged too, safe-input mode or not. So
  // where it might go wrong -- wherever there is a curved face to join -- it
  // is tried on a copy first, and run on the real thing only if the copy came
  // out sound.
  bool curved = false;
  if (!flatOnly)
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More() && !curved; f.Next())
      curved = BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType() != GeomAbs_Plane;
  auto leaveAlone = [&] {
    // As if it had never been run: the input, and a history that maps every
    // face to itself.
    try { u.Initialize(given, Standard_True, Standard_True, Standard_True); } catch (...) {}
    return given;
  };
  if (curved) {
    bool sound = false;
    try {
      OCC_CATCH_SIGNALS
      BRepBuilderAPI_Copy copy(s, Standard_True, Standard_False);
      ShapeUpgrade_UnifySameDomain trial;
      setUp(trial, copy.Shape());
      trial.Build();
      const TopoDS_Shape made = trial.Shape();
      sound = !made.IsNull() && BRepCheck_Analyzer(made).IsValid() == Standard_True;
    } catch (const Standard_Failure&) { sound = false; }
    catch (...) { sound = false; }
    if (!sound) return leaveAlone();
  }
  try {
    OCC_CATCH_SIGNALS
    prepare();
    u.Build();
    const TopoDS_Shape joined = u.Shape();
    if (!joined.IsNull()) return joined;
  } catch (const Standard_Failure&) {}
  catch (...) {}
  return leaveAlone();
}

}  // namespace fc
