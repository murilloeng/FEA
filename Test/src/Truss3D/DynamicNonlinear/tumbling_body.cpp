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
	Box of 8 nodes and 24 stiff bars (edges and face diagonals) floating freely, without supports or loads. It starts
	spinning around its middle axis of inertia, with a small component around the first one. That rotation is unstable:
	the box keeps turning over (tennis racket or Dzhanibekov effect).
	The reference is the integration of the Euler equations, with the inertia of the 24 uniform bars.
	Without loads the convergence can not be relative to them, so a fixed tolerance is used.
*/

//data
static const double T = 6.00e+00;
static const double w1 = 1.00e-01;
static const double w2 = 1.00e+01;
static const double L[] = {6.00e-01, 4.00e-01, 2.00e-01};
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;

void test::truss3D::dynamic_nonlinear::tumbling_body(void)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//nodes
	for(uint32_t i = 0; i < 8; i++)
	{
		const double x1 = i & 1 ? +L[0] / 2 : -L[0] / 2;
		const double x2 = i & 2 ? +L[1] / 2 : -L[1] / 2;
		const double x3 = i & 4 ? +L[2] / 2 : -L[2] / 2;
		model.mesh()->create_node(x1, x2, x3);
		//initials: v = w x x
		model.boundary()->create_initial(i, dof::Translation_1, 0, +w2 * x3);
		model.boundary()->create_initial(i, dof::Translation_2, 0, -w1 * x3);
		model.boundary()->create_initial(i, dof::Translation_3, 0, w1 * x2 - w2 * x1);
	}
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//elements: all pairs of nodes except the space diagonals
	for(uint32_t i = 0; i < 8; i++)
	{
		for(uint32_t j = i + 1; j < 8; j++)
		{
			if((i ^ j) == 7) continue;
			model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i, j});
			((fea::mesh::elements::Truss3D*) model.mesh()->elements().back())->section(&section);
			((fea::mesh::elements::Truss3D*) model.mesh()->elements().back())->material(&material);
		}
	}
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(12000);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(7);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_1);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-06);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/data.txt", {
		{7, dof::Translation_1}, {7, dof::Translation_2}, {7, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(1.00e-03);
		validator.item(i)->load_numeric("Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/data.txt", 9, 3 * i);
		validator.item(i)->load_reference("Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/reference.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Truss 3D/Dynamic Nonlinear/Tumbling Body/plot.gp");
}