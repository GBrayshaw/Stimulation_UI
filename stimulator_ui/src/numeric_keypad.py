"""
Numeric keypad widget for touchscreen input on Tkinter applications.
Supports both mouse clicks and touchscreen input via multiple input methods.
"""

from tkinter import Toplevel, Frame, Button, Label, Entry, END
import time


class NumericKeypad:
    """A numeric keypad dialog for touchscreen input."""
    
    def __init__(self, parent, initial_value="", allow_decimal=True, max_digits=10):
        """
        Create a numeric keypad dialog.
        
        Args:
            parent: Parent window
            initial_value: Initial value to display in input field
            allow_decimal: Whether to allow decimal point input
            max_digits: Maximum number of digits allowed
        """
        print("DEBUG: NumericKeypad.__init__ starting")
        self.parent = parent
        self.allow_decimal = allow_decimal
        self.max_digits = max_digits
        self.result = None
        self.last_press_time = 0  # Debounce tracking
        self.debounce_ms = 100  # Minimum time between presses (milliseconds)
        
        # Create the keypad window
        self.window = Toplevel(parent)
        self.window.title("Number Input")
        self.window.resizable(False, False)
        self.window.geometry("350x550")
        self.window.attributes('-topmost', True)
        
        print(f"DEBUG: Toplevel window created: {self.window}")
        
        # Create input display area
        display_frame = Frame(self.window, bg="#f0f0f0", relief="sunken", bd=2)
        display_frame.grid(row=0, column=0, columnspan=3, padx=10, pady=10, sticky="ew")
        
        label = Label(display_frame, text="Enter Value:", bg="#f0f0f0", font=("Arial", 10, "bold"))
        label.pack(anchor="w", padx=5, pady=(5, 2))
        
        self.input_field = Entry(display_frame, font=("Arial", 20, "bold"), justify="right", width=12)
        self.input_field.pack(padx=5, pady=(2, 5), fill="x")
        
        if initial_value:
            self.input_field.insert(0, str(initial_value))
        
        # Bind Return key on input field to submit (OK)
        self.input_field.bind("<Return>", lambda e: self._on_ok())
        
        print("DEBUG: Input field created")
        
        # Create button grid
        self._create_buttons()
        
        print("DEBUG: Buttons created")
        
        # Configure grid weights - AFTER buttons are created
        self.window.grid_columnconfigure(0, weight=1)
        self.window.grid_columnconfigure(1, weight=1)
        self.window.grid_columnconfigure(2, weight=1)
        
        for row in range(1, 6):
            self.window.grid_rowconfigure(row, weight=1)
        
        # Update window
        self.window.update_idletasks()
        
        # Make keypad a child window of parent (proper transient behavior)
        self.window.transient(self.parent)
        
        # Ensure window has focus and is on top
        self.window.lift()
        self.window.focus_set()
        
        # Release any grabs from parent window
        try:
            self.parent.grab_release()
        except:
            pass
        
        # Give keypad GLOBAL exclusive input focus (not just within parent)
        self.window.grab_set_global()
        
        print("DEBUG: Keypad window opened with GLOBAL exclusive input focus")
        
        # Bind keyboard input as fallback for touchscreen
        self.window.bind("<Key-0>", lambda e: self._on_button_press("0"))
        self.window.bind("<Key-1>", lambda e: self._on_button_press("1"))
        self.window.bind("<Key-2>", lambda e: self._on_button_press("2"))
        self.window.bind("<Key-3>", lambda e: self._on_button_press("3"))
        self.window.bind("<Key-4>", lambda e: self._on_button_press("4"))
        self.window.bind("<Key-5>", lambda e: self._on_button_press("5"))
        self.window.bind("<Key-6>", lambda e: self._on_button_press("6"))
        self.window.bind("<Key-7>", lambda e: self._on_button_press("7"))
        self.window.bind("<Key-8>", lambda e: self._on_button_press("8"))
        self.window.bind("<Key-9>", lambda e: self._on_button_press("9"))
        self.window.bind("<Key-period>", lambda e: self._on_button_press("."))
        self.window.bind("<Key-BackSpace>", lambda e: self._on_button_press("←"))
        self.window.bind("<Return>", lambda e: self._on_ok())
        self.window.bind("<Escape>", lambda e: self._on_cancel())
    
    def _create_buttons(self):
        """Create the numeric keypad buttons."""
        # Button layout
        layout = [
            ["7", "8", "9"],
            ["4", "5", "6"],
            ["1", "2", "3"],
            ["0", ".", "←"],
        ]
        
        print("DEBUG: Starting button creation")
        # Create number buttons
        for row_idx, row in enumerate(layout, start=1):
            print(f"DEBUG: Creating row {row_idx}: {row}")
            for col_idx, text in enumerate(row):
                self._create_button(text, row_idx, col_idx)
        
        # Create OK button
        def on_ok_click():
            print("DEBUG: on_ok_click called")
            self._on_ok()
        
        btn_ok = Button(
            self.window,
            text="OK",
            font=("Arial", 14, "bold"),
            width=8,
            height=2,
            bg="#4CAF50",
            fg="white",
            activebackground="#45a049",
            command=on_ok_click,
            takefocus=1
        )
        btn_ok.grid(row=5, column=0, columnspan=2, padx=5, pady=10, sticky="ew")
        btn_ok.bind("<space>", lambda e: on_ok_click())
        btn_ok.bind("<Return>", lambda e: on_ok_click())
        btn_ok.bind("<Button-1>", lambda e: on_ok_click())
        
        # Create Cancel button
        def on_cancel_click():
            print("DEBUG: on_cancel_click called")
            self._on_cancel()
        
        btn_cancel = Button(
            self.window,
            text="Cancel",
            font=("Arial", 14, "bold"),
            width=8,
            height=2,
            bg="#f44336",
            fg="white",
            activebackground="#da190b",
            command=on_cancel_click,
            takefocus=1
        )
        btn_cancel.grid(row=5, column=2, columnspan=1, padx=5, pady=10, sticky="ew")
        btn_cancel.bind("<space>", lambda e: on_cancel_click())
        btn_cancel.bind("<Escape>", lambda e: on_cancel_click())
        btn_cancel.bind("<Button-1>", lambda e: on_cancel_click())
    
    def _create_button(self, text, row, col):
        """Create a single button."""
        # Determine button color and function
        if text in ["0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "."]:
            bg_color = "#4A90E2"
            fg_color = "white"
            active_bg = "#2E5C8A"
            enabled = True
            
            # Disable decimal if needed
            if text == "." and not self.allow_decimal:
                enabled = False
                bg_color = "#999999"
                fg_color = "#666666"
        else:
            bg_color = "#2196F3"
            fg_color = "white"
            active_bg = "#1565C0"
            enabled = True
        
        print(f"DEBUG: Creating button '{text}' at row={row}, col={col}")
        
        # Create handler - capture text in closure
        def on_click(t=text):
            print(f"DEBUG: on_click called for '{t}'")
            self._on_button_press(t)
        
        # Create button with simple command handler
        btn = Button(
            self.window,
            text=text,
            font=("Arial", 18, "bold"),
            width=6,
            height=3,
            bg=bg_color,
            fg=fg_color,
            activebackground=active_bg,
            relief="raised",
            bd=2,
            state="normal" if enabled else "disabled",
            command=on_click,
            takefocus=1
        )
        btn.grid(row=row, column=col, padx=5, pady=5, sticky="nsew")
        
        # Bind Space and Return when button has focus (for keyboard navigation)
        btn.bind("<space>", lambda e: on_click())
        btn.bind("<Return>", lambda e: on_click())
        btn.bind("<Button-1>", lambda e: on_click())
        
        print(f"DEBUG: Button '{text}' grid placed at ({row},{col})")
    
    def _on_button_press(self, text):
        """Handle button press with debouncing."""
        # Debounce: ignore if pressed too soon after last press
        current_time = time.time() * 1000  # Convert to milliseconds
        if current_time - self.last_press_time < self.debounce_ms:
            print(f"DEBUG: Button '{text}' ignored (debounced)")
            return
        
        self.last_press_time = current_time
        
        print(f"DEBUG: Button pressed: {text}")  # Debug output
        current = self.input_field.get()
        
        if text == "←":
            # Backspace
            if len(current) > 0:
                self.input_field.delete(len(current) - 1, END)
                print(f"DEBUG: Backspace. Current value: {self.input_field.get()}")
        
        elif text == ".":
            # Decimal point - only once
            if self.allow_decimal and "." not in current:
                self.input_field.insert(END, ".")
                print(f"DEBUG: Decimal added. Current value: {self.input_field.get()}")
        
        else:
            # Number - add it
            if len(current) < self.max_digits:
                self.input_field.insert(END, text)
                print(f"DEBUG: Digit added: {text}. Current value: {self.input_field.get()}")
    
    def _on_ok(self):
        """OK button pressed."""
        # Debounce
        current_time = time.time() * 1000
        if current_time - self.last_press_time < self.debounce_ms:
            print(f"DEBUG: OK button ignored (debounced)")
            return
        self.last_press_time = current_time
        
        print("DEBUG: OK button pressed")
        value = self.input_field.get().strip()
        
        if value and value != "-":
            try:
                float(value)
                self.result = value
                print(f"DEBUG: Value accepted: {value}")
            except ValueError:
                print(f"DEBUG: Invalid value: {value}")
                self.input_field.delete(0, END)
                self.input_field.insert(0, "Invalid")
                self.window.after(1000, lambda: self.input_field.delete(0, END))
                return
        else:
            self.result = ""
        
        # Release grab before destroying window
        try:
            self.window.grab_release()
        except:
            pass
        self.window.destroy()
    
    def _on_cancel(self):
        """Cancel button pressed."""
        # Debounce
        current_time = time.time() * 1000
        if current_time - self.last_press_time < self.debounce_ms:
            print(f"DEBUG: Cancel button ignored (debounced)")
            return
        self.last_press_time = current_time
        
        print("DEBUG: Cancel button pressed")
        self.result = None
        
        # Release grab before destroying window
        try:
            self.window.grab_release()
        except:
            pass
        self.window.destroy()
    
    def show(self):
        """Display keypad and wait for result."""
        # Schedule a re-grab to ensure input focus is maintained
        self.window.after(50, lambda: self._ensure_grab())
        self.parent.wait_window(self.window)
        return self.result
    
    def _ensure_grab(self):
        """Ensure keypad maintains input grab."""
        try:
            if self.window.winfo_exists():
                self.window.grab_set_global()
                self.window.focus_set()
                print("DEBUG: GLOBAL input grab re-ensured")
        except:
            pass


def show_numeric_keypad(parent, initial_value="", allow_decimal=True):
    """
    Show a numeric keypad dialog.
    
    Args:
        parent: Parent window
        initial_value: Initial value
        allow_decimal: Allow decimal input
    
    Returns:
        Entered value or None if cancelled
    """
    keypad = NumericKeypad(parent, initial_value, allow_decimal)
    return keypad.show()
