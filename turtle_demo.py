import turtle

screen = turtle.Screen()
screen.setup(500, 500)
screen.bgcolor("black")
screen.tracer(0)

t = turtle.Turtle()
t.shape("circle")
t.color("white")
t.penup()

FRAMES = 60


def step(i=0):
    if i < FRAMES:
        # Wide travel range so the motion is actually visible on a 500x500 canvas.
        t.setposition(-200 + i * (400 / FRAMES), 0)
        screen.update()
        screen.ontimer(lambda: step(i + 1), 40)
    else:
        screen.ontimer(turtle.bye, 2000)


step()
turtle.mainloop()
