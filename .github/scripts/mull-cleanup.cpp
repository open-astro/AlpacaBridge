// SPDX-License-Identifier: AGPL-3.0-or-later
// Run before Mull 0.39.1. Clang gives a temporary's cleanup the source line of
// the expression that created it. Mull can then remove just that cleanup and
// report the source call as surviving. Give only the destructor a compiler-
// generated location (line zero). Keep the call and its debug scope intact.
#include <llvm/Analysis/ValueTracking.h>
#include <llvm/Demangle/Demangle.h>
#include <llvm/IR/DebugInfo.h>
#include <llvm/Passes/PassBuilder.h>
#include <llvm/Passes/PassPlugin.h>

namespace {
bool isDestructor(llvm::StringRef name) {
    // Itanium ABI complete and base destructors. A method named D1 also ends in D1Ev.
    if (!name.ends_with("D1Ev") && !name.ends_with("D2Ev")) return false;
    llvm::ItaniumPartialDemangler symbol;
    return !symbol.partialDemangle(name.str().c_str()) && symbol.isCtorOrDtor();
}

// A braced list destroys each element through a pointer into its array.
// Only mark storage that Clang can trace entirely to unnamed stack slots.
bool isTemporary(llvm::Value* object) {
    llvm::SmallVector<const llvm::Value*, 2> bases;
    llvm::getUnderlyingObjects(object, bases);
    return !bases.empty() && llvm::all_of(bases, [](const llvm::Value* base) {
        return llvm::isa<llvm::AllocaInst>(base) && llvm::findDbgDeclares(const_cast<llvm::Value*>(base)).empty();
    });
}

struct MarkCleanup : llvm::PassInfoMixin<MarkCleanup> {
    llvm::PreservedAnalyses run(llvm::Module& module, llvm::ModuleAnalysisManager&) {
        for (auto& callee : module) {
            if (!isDestructor(callee.getName())) continue;
            for (auto* user : callee.users()) {
                auto* call = llvm::dyn_cast<llvm::CallBase>(user);
                if (!call || call->getCalledFunction() != &callee || !call->getDebugLoc()) continue;
                if (isTemporary(call->getArgOperand(0)))
                    call->setDebugLoc(llvm::DILocation::get(module.getContext(), 0, 0, call->getDebugLoc().getScope()));
            }
        }
        return llvm::PreservedAnalyses::all();
    }
};
}  // namespace

extern "C" llvm::PassPluginLibraryInfo llvmGetPassPluginInfo() {
    return {LLVM_PLUGIN_API_VERSION, "mull-cleanup", LLVM_VERSION_STRING, [](llvm::PassBuilder& builder) {
                builder.registerPipelineStartEPCallback(
                    [](llvm::ModulePassManager& passes, llvm::OptimizationLevel) { passes.addPass(MarkCleanup()); });
            }};
}
