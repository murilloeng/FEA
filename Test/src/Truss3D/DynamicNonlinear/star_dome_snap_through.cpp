//std
#include <cmath>
#include <string>

//Test
#include "FEA/Test/inc/Truss3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Truss3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	The 24 bar star dome of the static example, with its crown load applied suddenly and kept constant. The static limit
	load is 315.6. The crown passes to the other side at a smaller load, because of the kinetic energy: the integration
	of the reference gives about 243.7, which is 77% of it. The loads 230 and 260 are tested, one at each side.
	The reference is an independent integration of the equations of the 7 free nodes, not published data. The specific
	mass is a unit value.
*/

//data
static const double T = 6.00e+00;
static const double R1 = 2.50e+01;
static const double R2 = 5.00e+01;
static const double H1 = 8.216e+00;
static const double H2 = 6.216e+00;
static const double E = 1.00e+06;
static const double A = 1.00e+00;
static const double r = 1.00e+00;

static void run(double P, const char* name, bool draw)
{
	//data
	fea::Model model;
	sections::Generic section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	const std::string folder = "Test/data/Truss 3D/Dynamic Nonlinear/Star Dome Snap Through/";
	//nodes
	model.mesh()->create_node(0, 0, H1);
	for(uint32_t i = 0; i < 6; i++)
	{
		const double t = M_PI / 3 * i;
		model.mesh()->create_node(R1 * cos(t), R1 * sin(t), H2);
	}
	for(uint32_t i = 0; i < 6; i++)
	{
		const double t = M_PI / 3 * i + M_PI / 6;
		model.mesh()->create_node(R2 * cos(t), R2 * sin(t), 0);
	}
	//elements
	section.area(A);
	material.specific_mass(r);
	material.elastic_modulus(E);
	for(uint32_t i = 0; i < 6; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {0, i + 1});
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i + 1, (i + 1) % 6 + 1});
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i + 1, i + 7});
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i + 1, (i + 5) % 6 + 7});
	}
	for(uint32_t i = 0; i < 24; i++)
	{
		((fea::mesh::elements::Truss3D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Truss3D*) model.mesh()->element(i))->material(&material);
	}
	fea::mesh::elements::Truss::strain_measure(strain::Quadratic);
	//supports
	for(uint32_t i = 0; i < 6; i++)
	{
		model.boundary()->create_support(i + 7, dof::Translation_1);
		model.boundary()->create_support(i + 7, dof::Translation_2);
		model.boundary()->create_support(i + 7, dof::Translation_3);
	}
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(0, dof::Translation_3, -P);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(12000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_3);
	//solve
	model.solve();
	//save
	model.save_results(folder.c_str());
	model.analysis()->solver_dynamic_nonlinear()->save((folder + name + ".txt").c_str(), {
		{0, dof::Translation_3}, {1, dof::Translation_1}, {1, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(1.00e-03);
		validator.item(i)->load_numeric((folder + name + ".txt").c_str(), 9, 3 * i);
		validator.item(i)->load_reference((folder + "reference-" + name + ".dat").c_str(), 0, i + 1);
	}
	//validate
	printf("Load %s: ", name);
	validator.validate();
	//draw
	if(draw) fea::draw::Engine(&model).start();
}

void test::truss3D::dynamic_nonlinear::star_dome_snap_through(void)
{
	run(2.30e+02, "230", false);
	run(2.60e+02, "260", true);
	fea::draw::Engine::plot("Test/data/Truss 3D/Dynamic Nonlinear/Star Dome Snap Through/plot.gp");
}