//std
#include <cmath>
#include <string>

//Test
#include "FEA/Test/inc/Truss2D.hpp"

//Sections
#include "Sections/inc/Circle.hpp"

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
#include "FEA/inc/Mesh/Elements/Mechanic/Truss2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	von Mises truss with its load applied suddenly and kept constant. With y = H + u and the Quadratic measure the bars
	carry P = -EA * y * (y * y - H * H) / L^3, whose maximum is the static limit load 2 * EA * (H / L)^3 / (3 * sqrt(3)).
	The apex passes to the other side as soon as the work of the load exceeds the energy stored by the bars, which
	happens at Pc = 8 * EA * (H / L)^3 / 27, only 77% of the static limit. The loads 0.95 * Pc and 1.05 * Pc are tested:
	the truss oscillates around the initial side with the first one and snaps through with the second one.
	The velocity is linear along the bars, so their mass m is seen by the apex as 2 * m / 3 in total.
*/

//data
static const double H = 1.00e-01;
static const double R = 1.00e+00;
static const double d = 3.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;
static const double T = 5.00e-02;
static const double L = sqrt(H * H + R * R);

static void run(double p, uint32_t index, const char* name, bool draw)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	const std::string folder = "Test/data/Truss 2D/Dynamic Nonlinear/von Mises Snap Through/";
	//nodes
	model.mesh()->create_node(-R, 0, 0);
	model.mesh()->create_node(+0, H, 0);
	model.mesh()->create_node(+R, 0, 0);
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//elements
	for(uint32_t i = 0; i < 2; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Truss2D, {i, i + 1});
		((fea::mesh::elements::Truss2D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Truss2D*) model.mesh()->element(i))->material(&material);
	}
	fea::mesh::elements::Truss::strain_measure(strain::Quadratic);
	//supports
	model.boundary()->create_support(1, dof::Translation_1);
	for(uint32_t i : {0, 2})
	{
		model.boundary()->create_support(i, dof::Translation_1);
		model.boundary()->create_support(i, dof::Translation_2);
	}
	//loads
	const double Pc = 8 * E * section.area() * pow(H / L, 3) / 27;
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(1, dof::Translation_2, -p * Pc);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(5000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(1);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	//solve
	model.solve();
	//save
	model.save_results(folder.c_str());
	model.analysis()->solver_dynamic_nonlinear()->save((folder + name + ".txt").c_str(), {{1, dof::Translation_2}});
	//validator
	validator.create_item();
	validator.item(0)->tolerance(1.00e-03);
	validator.item(0)->load_numeric((folder + name + ".txt").c_str(), 3, 0);
	validator.item(0)->load_reference((folder + "reference.dat").c_str(), 0, index);
	//validate
	printf("%s: ", name);
	validator.validate();
	//draw
	if(draw) fea::draw::Engine(&model).start();
}

void test::truss2D::dynamic_nonlinear::von_mises_snap_through(void)
{
	run(0.95, 1, "Below", false);
	run(1.05, 2, "Above", true);
	fea::draw::Engine::plot("Test/data/Truss 2D/Dynamic Nonlinear/von Mises Snap Through/plot.gp");
}