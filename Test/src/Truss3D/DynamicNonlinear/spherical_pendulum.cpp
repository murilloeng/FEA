//std
#include <cmath>

//Test
#include "FEA/Test/inc/Truss3D.hpp"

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
#include "FEA/inc/Mesh/Elements/Mechanic/Truss3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	Uniform bar hinged at one end, with gravity along -3, launched sideways from an inclined position so that it swings
	and turns around the vertical at the same time. With I = m * L^2 / 3 and the weight at L / 2, the bar direction n
	follows n'' = w^2 * (e - (e . n) * n) - (n' . n') * n, with w^2 = 3 * g / (2 * L) and e pointing down.
	The consistent nodal load of the weight is m * g / 2 at the free node.
*/

//data
static const double T = 5.00e+00;
static const double L = 1.00e+00;
static const double v = 2.00e+00;
static const double q = M_PI / 3;
static const double g = 9.81e+00;
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;

void test::truss3D::dynamic_nonlinear::spherical_pendulum(void)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//nodes
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(L * sin(q), 0, -L * cos(q));
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//elements
	model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {0, 1});
	((fea::mesh::elements::Truss3D*) model.mesh()->element(0))->section(&section);
	((fea::mesh::elements::Truss3D*) model.mesh()->element(0))->material(&material);
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	//initials
	model.boundary()->create_initial(1, dof::Translation_2, 0, v);
	//loads
	const double m = r * section.area() * L;
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(1, dof::Translation_3, -m * g / 2);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(2000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(1);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_3);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 3D/Dynamic Nonlinear/Spherical Pendulum");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Truss 3D/Dynamic Nonlinear/Spherical Pendulum/data.txt", {
		{1, dof::Translation_1}, {1, dof::Translation_2}, {1, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(1.00e-03);
		validator.item(i)->load_numeric("Test/data/Truss 3D/Dynamic Nonlinear/Spherical Pendulum/data.txt", 9, 3 * i);
		validator.item(i)->load_reference("Test/data/Truss 3D/Dynamic Nonlinear/Spherical Pendulum/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Truss 3D/Dynamic Nonlinear/Spherical Pendulum/plot.gp");
}