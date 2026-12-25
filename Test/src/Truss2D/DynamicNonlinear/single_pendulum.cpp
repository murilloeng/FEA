//std
#include <cmath>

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
	Uniform bar hinged at one end and released from the horizontal. The mass comes from the bar itself, so this is a
	physical pendulum: with I = m * L^2 / 3 and the weight at L / 2 the motion is the one of a simple pendulum with
	w^2 = 3 * g / (2 * L). The consistent nodal load of the weight is m * g / 2 at the free node.
	The bar is stiff (EA / (m * g) of order 1e6), so its stretch is negligible.
*/

//data
static const double np = 2;
static const double L = 1.00e+00;
static const double g = 9.81e+00;
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;

void test::truss2D::dynamic_nonlinear::single_pendulum(void)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	const double T = 4 * std::comp_ellint_1(sin(M_PI / 4)) / sqrt(3 * g / L / 2);
	//nodes
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(L, 0, 0);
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
	//loads
	const double m = r * section.area() * L;
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(1, dof::Translation_2, -m * g / 2);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(np * T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(2000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(1);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 2D/Dynamic Nonlinear/Single Pendulum");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Truss 2D/Dynamic Nonlinear/Single Pendulum/data.txt", {
		{1, dof::Translation_1}, {1, dof::Translation_2}
	});
	//validator
	for(uint32_t i = 0; i < 2; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(1.00e-03);
		validator.item(i)->load_numeric("Test/data/Truss 2D/Dynamic Nonlinear/Single Pendulum/data.txt", 6, 3 * i);
		validator.item(i)->load_reference("Test/data/Truss 2D/Dynamic Nonlinear/Single Pendulum/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Truss 2D/Dynamic Nonlinear/Single Pendulum/plot.gp");
}