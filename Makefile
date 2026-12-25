#compiler
CXX = g++
WARS = -Wall -Werror
INCS = -I .. -I /usr/include/freetype2
LIBS = -l openblas -l umfpack -l arpack -l quadrule -l fftw3 -l gmsh -l glfw
CXXFLAGS = -std=c++23 -fPIC -pipe -fopenmp -MT $@ -MMD -MP -MF $(subst .o,.d, $@) $(DEFS) $(INCS) $(WARS)

#mode
ifneq ($(m), r)
	mode = debug
	CXXFLAGS += -ggdb3
else
	mode = release
	CXXFLAGS += -Ofast
endif

#ouput
out_lib = dist/$(mode)/libfea.so
out_exe = Test/dist/$(mode)/test.out

#libraries
libMath = ../Math/dist/$(mode)/libmath.so
libCanvas = ../Canvas/dist/$(mode)/libcanvas.so
libSections = ../Sections/dist/$(mode)/libsections.so
libMaterials = ../Materials/dist/$(mode)/libmaterials.so

#sources
src_lib := $(sort $(shell find -path './src/*.cpp'))
src_exe := $(sort $(shell find -path './Test/src/*.cpp'))

#objects
obj_lib = $(sort $(subst ./src/,build/$(mode)/,$(subst .cpp,.o,$(src_lib))))
obj_exe = $(sort $(subst ./Test/src/,Test/build/$(mode)/, $(subst .cpp,.o,$(src_exe))))

#dependencies
dep_lib = $(subst .o,.d,$(obj_lib))
dep_exe = $(subst .o,.d,$(obj_exe))

#rules
all : exe

run : exe
	./$(out_exe)

debug : exe
	gdb ./$(out_exe)

lib : canvas sections materials $(out_lib)
	@echo 'library - $(mode): complete!'

exe : lib $(out_exe)
	@echo 'executable - $(mode): complete!'

canvas : 
	+@cd ../Canvas && $(MAKE) -f Makefile lib m=$m

sections : canvas
	+@cd ../Sections && $(MAKE) -f Makefile lib m=$m

materials :
	+@cd ../Materials && $(MAKE) -f Makefile lib m=$m

$(out_lib) : $(obj_lib)
	@mkdir -p $(dir $@)
	@g++ -shared -o $(out_lib) $(obj_lib)
	@echo 'linking - $(mode): $@'

$(out_exe) : $(obj_exe)
	@mkdir -p $(dir $@)
	@g++ -fopenmp -o $(out_exe) $(obj_exe) $(out_lib) $(libMaterials) $(libSections) $(libMath) $(libCanvas) $(LIBS)
	@echo 'linking - $(mode): $@'

build/$(mode)/%.o : src/%.cpp build/$(mode)/%.d
	@mkdir -p $(dir $@)
	@echo 'compiling - $(mode): $<'
	@$(CXX) $(CXXFLAGS) -c $< -o $@

Test/build/$(mode)/%.o : Test/src/%.cpp Test/build/$(mode)/%.d
	@mkdir -p $(dir $@)
	@echo 'compiling - $(mode): $<'
	@$(CXX) $(CXXFLAGS) -c $< -o $@

$(dep_lib) : ;

$(dep_exe) : ;

-include $(dep_lib)

-include $(dep_exe)

clean :
	@rm -rf dist/$(mode)
	@rm -rf build/$(mode)
	@rm -rf Test/dist/$(mode)
	@rm -rf Test/build/$(mode)
	@echo 'clean - $(mode): complete!'

print-% :
	@echo $* = $($*)

.PHONY : all clean print-%