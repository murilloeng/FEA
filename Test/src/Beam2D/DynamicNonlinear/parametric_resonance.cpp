//std
#include <cmath>
#include <string>

//Test
#include "FEA/Test/inc/Beam2D.hpp"

//Sections
#include "Sections/inc/Rectangle.hpp"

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
#include "FEA/inc/Mesh/Elements/Mechanic/Beam2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Pinned beam under the axial load P = p * Pc * sin(s * w * t), where Pc is the Euler load and w the first frequency.
	The load never bends a straight beam, but the amplitude q of the first mode follows the Mathieu equation
	q'' + w^2 * (1 - p * sin(s * w * t)) * q = 0. With s = 2 the rest position is unstable, even for loads far below the
	Euler one, and a small vibration grows exponentially. With s = 1.5 it remains small.
	The reference is the integration of the Mathieu equation.
*/

//data
static const double np = 10;
static const uint32_t ne = 60;
static const double p = 3.00e-01;
static const double L = 1.00e+00;
static const double d = 1.00e-02;
static const double a = 1.00e-04;
static const double E = 2.10e+11;
static const double r = 7.85e+03;

static void run(double s, uint32_t index, const char* name, bool draw)
{
	//data
	fea::Model model;
	sections::Rectangle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	const std::string folder = "Test/data/Beam 2D/Dynamic Nonlinear/Parametric Resonance/";
	//section
	section.width(d);
	section.height(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//frequency
	const double k = M_PI / L;
	const double A = section.area();
	const double I = section.inertia(1);
	const double Pc = E * I * k * k;
	const double w = k * k * sqrt(E * I / r / (A + I * k * k));
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * L / ne, 0, 0);
	}
	//elements
	for(uint32_t i = 0; i < ne; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Beam2D, {i, i + 1});
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->material(&material);
	}
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(ne, dof::Translation_2);
	//initials
	for(uint32_t i = 0; i <= ne; i++)
	{
		const double x = i * L / ne;
		model.boundary()->create_initial(i, dof::Translation_2, 0, a * w * sin(k * x));
		model.boundary()->create_initial(i, dof::Rotation_3, 0, a * w * k * cos(k * x));
	}
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne, dof::Translation_1, -p * Pc);
	model.boundary()->load_case(0)->load_node(0)->time_function([s, w](double t){ return sin(s * w * t); });
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(np * 2 * M_PI / w);
	model.analysis()->solver_dynamic_nonlinear()->step_max(4000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne / 2);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-04);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results(folder.c_str());
	model.analysis()->solver_dynamic_nonlinear()->save((folder + name + ".txt").c_str(), {{ne / 2, dof::Translation_2}});
	//validator: number of periods and amplitude ratio
	validator.create_item();
	validator.item(0)->adjuster_numeric([w](double& t, double& v){ t *= w / 2 / M_PI, v /= a; });
	validator.item(0)->load_numeric((folder + name + ".txt").c_str(), 3, 0);
	validator.item(0)->load_reference((folder + "reference.dat").c_str(), 0, index);
	//validate
	printf("%s: ", name);
	validator.validate();
	//draw
	if(draw) fea::draw::Engine(&model).start();
}

void test::beam2D::dynamic_nonlinear::parametric_resonance(void)
{
	run(1.50, 1, "stable", false);
	run(2.00, 2, "unstable", true);
	fea::draw::Engine::plot("Test/data/Beam 2D/Dynamic Nonlinear/Parametric Resonance/plot.gp");
}