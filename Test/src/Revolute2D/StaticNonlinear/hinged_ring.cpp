//std
#include <cmath>

//Test
#include "FEA/Test/inc/Revolute2D.hpp"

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
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/StaticNonlinear.hpp"

/*
	Circular ring cut in two halves linked by hinges, which is pulled apart at the hinges. The reference is the exact
	solution of the inextensible elastica, see reference.py.
*/

//data
static const uint32_t ne = 40;
static const double A = 1.00e+01;
static const double I = 1.00e-05;
static const double R = 1.00e+00;
static const double E = 2.10e+11;

void test::revolute2D::static_nonlinear::hinged_ring(void)
{
	//data
	fea::Model model;
	sections::Generic section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	//nodes: right and left halves, from the lower to the upper hinge
	for(uint32_t i = 0; i < 2; i++)
	{
		for(uint32_t j = 0; j <= ne; j++)
		{
			const double t = M_PI * j / ne;
			model.mesh()->create_node(i == 0 ? +R * sin(t) : -R * sin(t), -R * cos(t), 0);
		}
	}
	//joints
	model.mesh()->create_joint(joint::Revolute2D, {0, ne + 1});
	model.mesh()->create_joint(joint::Revolute2D, {ne, 2 * ne + 1});
	//elements
	section.area(A);
	section.inertia(1, I);
	material.elastic_modulus(E);
	for(uint32_t i = 0; i < 2 * ne; i++)
	{
		const uint32_t j = i < ne ? i : i + 1;
		model.mesh()->create_element(element::Beam2D, {j, j + 1});
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Beam2D*) model.mesh()->element(i))->material(&material);
	}
	//supports: symmetry
	model.boundary()->create_support(ne, dof::Translation_1);
	model.boundary()->create_support(ne / 2, dof::Translation_2);
	model.boundary()->create_support(3 * ne / 2 + 1, dof::Translation_2);
	//loads
	model.boundary()->create_load_case();
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->load_case(0)->create_load_node(0, dof::Translation_2, -2 * E * I / R / R);
	model.boundary()->load_case(0)->create_load_node(ne, dof::Translation_2, +2 * E * I / R / R);
	//setup
	model.analysis()->solver_static_nonlinear()->enable();
	model.analysis()->solver_static_nonlinear()->silent(true);
	model.analysis()->solver_static_nonlinear()->step_max(1000);
	model.analysis()->solver_static_nonlinear()->load_combination(0);
	model.analysis()->solver_static_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_static_nonlinear()->stop_criteria().load_max(1.00e+01);
	model.analysis()->solver_static_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_static_nonlinear()->stop_criteria().add_type(math::solvers::StopCriteria::Type::LoadLimitMaximum);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Revolute 2D/Static Nonlinear/Hinged Ring");
	model.analysis()->solver_static_nonlinear()->save("Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/data.txt", {
		{ne, dof::Translation_2}, {3 * ne / 2 + 1, dof::Translation_1}, {ne, dof::Rotation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->load_numeric("Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/data.txt", 3, i);
		validator.item(i)->load_reference("Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 2D/Static Nonlinear/Hinged Ring/plot.gp");
}