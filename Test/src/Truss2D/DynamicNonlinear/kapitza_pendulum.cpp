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
#include "FEA/inc/Boundary/Supports/Support.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	Uniform bar standing upside down on a support that shakes vertically as a * (1 - cos(w * t)). With q measured from
	the upward vertical: q'' = 3 / (2 * L) * (g + a * w^2 * cos(w * t)) * sin(q).
	For a small amplitude and a fast motion the inverted position becomes stable if a * w > sqrt(4 * g * L / 3), which
	is 3.62 m/s here (Kapitza). The support velocities 7.5 m/s and 2.5 m/s are tested: the bar swings around the upward
	vertical with the first one and falls with the second one.
*/

//data
static const double q = 1.00e-01;
static const double L = 1.00e+00;
static const double a = 5.00e-02;
static const double g = 9.81e+00;
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;

static void run(double w, double T, const char* name, bool draw)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	const std::string folder = "Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/";
	//nodes
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(L * sin(q), L * cos(q), 0);
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//elements
	model.mesh()->create_element(fea::mesh::elements::Type::Truss2D, {0, 1});
	((fea::mesh::elements::Truss2D*) model.mesh()->element(0))->section(&section);
	((fea::mesh::elements::Truss2D*) model.mesh()->element(0))->material(&material);
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	//motion
	model.boundary()->support(1)->state([w](double t){ return a * (1 - cos(w * t)); });
	model.boundary()->support(1)->velocity([w](double t){ return a * w * sin(w * t); });
	model.boundary()->support(1)->acceleration([w](double t){ return a * w * w * cos(w * t); });
	//loads
	const double m = r * section.area() * L;
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(1, dof::Translation_2, -m * g / 2);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(10000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(1);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_1);
	//solve
	model.solve();
	//save
	model.save_results(folder.c_str());
	model.analysis()->solver_dynamic_nonlinear()->save((folder + name + ".txt").c_str(), {
		{1, dof::Translation_1}, {1, dof::Translation_2}
	});
	//validator
	for(uint32_t i = 0; i < 2; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(1.00e-03);
		validator.item(i)->load_numeric((folder + name + ".txt").c_str(), 6, 3 * i);
		validator.item(i)->load_reference((folder + "reference-" + name + ".dat").c_str(), 0, i + 1);
	}
	//validate
	printf("%s: ", name);
	validator.validate();
	//draw
	if(draw) fea::draw::Engine(&model).start();
}

void test::truss2D::dynamic_nonlinear::kapitza_pendulum(void)
{
	run(1.50e+02, 3.00e+00, "stable", true);
	run(5.00e+01, 1.50e+00, "unstable", false);
	fea::draw::Engine::plot("Test/data/Truss 2D/Dynamic Nonlinear/Kapitza Pendulum/plot.gp");
}